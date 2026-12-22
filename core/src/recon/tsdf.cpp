#include "recon/tsdf.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "base/log.h"
#include "base/parallel.h"
#include "recon/mc_table.h"

namespace scany {
namespace {
inline int vi(int x, int y, int z) { return x | y << 3 | z << 6; }
constexpr float kS = 1.f / 32767;
}  // namespace

TsdfVolume::TsdfVolume(float voxel, float trunc) : voxel_(voxel), trunc_(trunc > 0 ? trunc : voxel * 4) { rehash(1 << 14); }
void TsdfVolume::clear() { blocks_.clear(); table_.clear(); rehash(1 << 14); frame_ = 0; }
void TsdfVolume::rehash(size_t n) {
  table_.assign(n, Slot{0, -1});
  for (size_t i = 0; i < blocks_.size(); i++) {
    uint64_t k = pack(blocks_[i]->key);
    size_t m = n - 1, j = hash(k) & m;
    while (table_[j].key) j = (j + 1) & m;
    table_[j] = {k, (int32_t)i};
  }
}
int32_t TsdfVolume::insert(const Vec3i& key) {
  uint64_t k = pack(key);
  int32_t f = lookup(k);
  if (f >= 0) return f;
  if ((blocks_.size() + 1) * 2 > table_.size()) rehash(table_.size() * 2);
  auto b = std::make_unique<Block>();
  b->key = key;
  for (auto& v : b->v) v = {32767, 0};
  memset(b->c, 0, sizeof b->c);
  blocks_.push_back(std::move(b));
  size_t m = table_.size() - 1, j = hash(k) & m;
  while (table_[j].key) j = (j + 1) & m;
  table_[j] = {k, (int32_t)blocks_.size() - 1};
  return (int32_t)blocks_.size() - 1;
}
const Block* TsdfVolume::find(const Vec3i& k) const { int32_t i = lookup(pack(k)); return i < 0 ? nullptr : blocks_[i].get(); }

size_t TsdfVolume::integrate(const IntegrateInput& in, size_t maxBlocks) {
  const ImageF& z = *in.z;
  const RigModel& cam = *in.cam;
  frame_++;
  const float bs = voxel_ * 8, inv8 = 1.f / bs;
  const Mat3f R = in.worldFromCam.linear();
  const Vec3f t = in.worldFromCam.translation();
  // 1) Blöcke entlang der Sehstrahlen im Abschneidebereich sammeln
  int step = std::max(1, (int)std::floor(bs * 0.6f * cam.fx / 1500.f));   // Pixelschritt < Blockgrösse auf 1,5 m
  step = std::min(step, 4);
  std::vector<std::vector<uint64_t>> found(z.h / 16 + 1);
  parallelFor(found.size(), 1, [&](size_t band) {
    auto& L = found[band];
    uint64_t last = 0;
    for (int y = (int)band * 16; y < std::min(z.h, (int)band * 16 + 16); y += step)
      for (int x = 0; x < z.w; x += step) {
        float d = z.at(x, y);
        if (d <= 0) continue;
        Vec3f dir = R * Vec3f((x - cam.cx) / cam.fx, (y - cam.cy) / cam.fy, 1);
        for (float s = d - trunc_; s <= d + trunc_ + 0.01f; s += std::min(trunc_, bs * 0.45f)) {
          Vec3i k = blockOf(t + dir * s, inv8);
          uint64_t p = pack(k);
          if (p != last) { L.push_back(p); last = p; }
        }
      }
    std::sort(L.begin(), L.end());
    L.erase(std::unique(L.begin(), L.end()), L.end());
  });
  std::vector<uint64_t> all;
  for (auto& L : found) all.insert(all.end(), L.begin(), L.end());
  std::sort(all.begin(), all.end());
  all.erase(std::unique(all.begin(), all.end()), all.end());
  std::vector<int32_t> act;
  act.reserve(all.size());
  for (uint64_t p : all) {
    int32_t i = lookup(p);
    if (i < 0) {
      if (blocks_.size() >= maxBlocks) continue;
      uint64_t q = p - 1;
      i = insert(Vec3i((int)(q >> 42) - (1 << 20), (int)(q >> 21 & 0x1fffff) - (1 << 20), (int)(q & 0x1fffff) - (1 << 20)));
    }
    act.push_back(i);
  }
  // 2) Voxel aktualisieren
  const Mat3f Rt = R.transpose();
  const Vec3f tc = -(Rt * t);
  const float invT = 1.f / trunc_, W = in.weight * 16, Wmax = std::min(65535.f, in.maxWeight * 16);
  const int nk = in.n ? std::max(1, (int)std::lround((float)z.w / in.n->w)) : 1;
  const int ck = in.rgb && !in.rgb->empty() ? std::max(1, (int)std::lround((float)z.w / in.rgb->w)) : 1;
  const bool col = in.rgb && !in.rgb->empty();
  parallelFor(act.size(), 16, [&](size_t ai) {
    Block& b = *blocks_[act[ai]];
    bool changed = false;
    Vec3f o = b.key.cast<float>() * bs;
    Vec3f base = Rt * (o + Vec3f::Constant(0)) + tc;
    Vec3f dx = Rt.col(0) * voxel_, dy = Rt.col(1) * voxel_, dz = Rt.col(2) * voxel_;
    for (int k = 0; k < 8; k++) for (int j = 0; j < 8; j++) {
      Vec3f p = base + dz * (float)k + dy * (float)j;
      for (int i = 0; i < 8; i++, p += dx) {
        if (p.z() < 10) continue;
        float iz = 1.f / p.z(), u = p.x() * iz * cam.fx + cam.cx, v = p.y() * iz * cam.fy + cam.cy;
        int ui = (int)std::floor(u), vv = (int)std::floor(v);
        if (ui < 0 || vv < 0 || ui >= z.w - 1 || vv >= z.h - 1) continue;
        float fu = u - ui, fv = v - vv;
        const float *r0 = z.row(vv) + ui, *r1 = r0 + z.w;
        float d00 = r0[0], d10 = r0[1], d01 = r1[0], d11 = r1[1], d;
        float mn = std::min(std::min(d00, d10), std::min(d01, d11)), mx = std::max(std::max(d00, d10), std::max(d01, d11));
        int nu = (int)(u + .5f), nv = (int)(v + .5f);
        if (mn > 0 && mx - mn < trunc_ * 0.8f) d = (1 - fv) * ((1 - fu) * d00 + fu * d10) + fv * ((1 - fu) * d01 + fu * d11);
        else d = z.at(nu, nv);
        if (d <= 0) continue;
        float s = d - p.z(), cosw = 1;
        if (in.n) {
          const Vec3f& n = in.n->at(std::min(nu / nk, in.n->w - 1), std::min(nv / nk, in.n->h - 1));
          if (n.squaredNorm() > 0.5f) {
            // Abstand senkrecht zur Oberfläche statt entlang z
            float c = -(n.x() * p.x() + n.y() * p.y() + n.z() * p.z()) * iz;
            c = std::clamp(c, 0.15f, 1.3f);
            s *= c;
            cosw = std::min(1.f, c);
          } else cosw = 0.3f;
        }
        if (s < -trunc_) continue;
        float f = std::min(1.f, s * invT);
        int idx = vi(i, j, k);
        Voxel& q = b.v[idx];
        float w1 = W * cosw * (s < 0 ? 1.f + 0.6f * s * invT : 1.f);   // hinter der Fläche schwächer
        if (w1 < 1) w1 = 1;
        float nw = q.w + w1;
        q.sdf = (int16_t)std::lround((q.sdf * (float)q.w + f * 32767 * w1) / nw);
        q.w = (uint16_t)std::min(nw, Wmax);
        changed = true;
        if (col && std::fabs(s) < trunc_ * 0.6f && cosw > 0.25f) {
          int cu = std::min(nu / ck, in.rgb->w - 1), cv = std::min(nv / ck, in.rgb->h - 1);
          const uint8_t* c = &in.rgb->at(cu, cv);
          if (c[0] | c[1] | c[2]) {
            VoxelColor& vc = b.c[idx];
            float cw = cosw * cosw * 4, n2 = vc.w + cw;
            vc.r = (uint8_t)((vc.r * vc.w + c[0] * cw) / n2 + .5f); vc.g = (uint8_t)((vc.g * vc.w + c[1] * cw) / n2 + .5f); vc.b = (uint8_t)((vc.b * vc.w + c[2] * cw) / n2 + .5f);
            vc.w = (uint8_t)std::min(60.f, std::max(1.f, n2));
          }
        }
      }
    }
    if (changed) b.touched = frame_;
  });
  return act.size();
}

/// Trilineare Abfrage mit Block-Zwischenspeicher je Thread.
struct Sampler {
  const TsdfVolume& V;
  Vec3i last{INT32_MAX, 0, 0};
  const Block* lb = nullptr;
  explicit Sampler(const TsdfVolume& v) : V(v) {}
  const Block* block(const Vec3i& k) { if (k != last) { last = k; lb = V.find(k); } return lb; }
  const Voxel* voxel(int x, int y, int z, const VoxelColor** c = nullptr) {
    const Block* b = block({x >> 3, y >> 3, z >> 3});
    if (!b) return nullptr;
    int i = vi(x & 7, y & 7, z & 7);
    if (c) *c = &b->c[i];
    return &b->v[i];
  }
  /// g = p / voxel
  bool tri(const Vec3f& g, float& s, float minW) {
    int x = (int)std::floor(g.x()), y = (int)std::floor(g.y()), z = (int)std::floor(g.z());
    float fx = g.x() - x, fy = g.y() - y, fz = g.z() - z, a[8];
    if ((x & 7) < 7 && (y & 7) < 7 && (z & 7) < 7) {
      const Block* b = block({x >> 3, y >> 3, z >> 3});
      if (!b) return false;
      const Voxel* p = &b->v[vi(x & 7, y & 7, z & 7)];
      static const int off[8] = {0, 1, 8, 9, 64, 65, 72, 73};
      for (int k = 0; k < 8; k++) { if (p[off[k]].w < minW) return false; a[k] = p[off[k]].sdf; }
    } else for (int k = 0; k < 8; k++) {
      const Voxel* p = voxel(x + (k & 1), y + (k >> 1 & 1), z + (k >> 2));
      if (!p || p->w < minW) return false;
      a[k] = p->sdf;
    }
    float c0 = (a[0] * (1 - fx) + a[1] * fx) * (1 - fy) + (a[2] * (1 - fx) + a[3] * fx) * fy;
    float c1 = (a[4] * (1 - fx) + a[5] * fx) * (1 - fy) + (a[6] * (1 - fx) + a[7] * fx) * fy;
    s = (c0 * (1 - fz) + c1 * fz) * kS;
    return true;
  }
  bool grad(const Vec3f& g, Vec3f& n, float minW) {
    float a, b;
    for (int k = 0; k < 3; k++) { Vec3f d = Vec3f::Zero(); d[k] = 0.8f; if (!tri(g + d, a, minW) || !tri(g - d, b, minW)) return false; n[k] = a - b; }
    float l = n.norm();
    if (l < 1e-6f) return false;
    n /= l;
    return true;
  }
};
bool TsdfVolume::sample(const Vec3f& p, float& s, float mw) const { Sampler q(*this); if (!q.tri(p / voxel_, s, mw * 16)) return false; s *= trunc_; return true; }

void TsdfVolume::raycast(const RigModel& cam, const Pose& T, float zMin, float zMax, ModelView& out, float minWeight) const {
  const int w = cam.w, h = cam.h;
  if (out.v.w != w || out.v.h != h) { out.v = Image<Vec3f>(w, h, 1, Vec3f(0, 0, 0)); out.n = out.v; out.gray = ImageU8(w, h); }
  out.w = w; out.h = h; out.cam = cam; out.worldFromCam = T;
  // Entfernungsbereich je 8x8-Kachel aus den vorhandenen Blöcken
  const int tw = (w + 7) / 8, th = (h + 7) / 8;
  const float bs = voxel_ * 8, rad = bs * 0.87f;
  const Pose Ti = T.inverse();
  const int parts = 8;
  std::vector<std::vector<Vec2f>> pr(parts, std::vector<Vec2f>((size_t)tw * th, Vec2f(1e9f, 0)));
  parallelFor(parts, 1, [&](size_t pi) {
    auto& R = pr[pi];
    for (size_t i = blocks_.size() * pi / parts; i < blocks_.size() * (pi + 1) / parts; i++) {
      Vec3f c = Ti * Vec3f((blocks_[i]->key.cast<float>() + Vec3f::Constant(.5f)) * bs);
      if (c.z() < zMin * 0.5f || c.z() - rad > zMax) continue;
      float u = c.x() / c.z() * cam.fx + cam.cx, v = c.y() / c.z() * cam.fy + cam.cy, r = rad / (c.z() - std::min(rad, c.z() * 0.5f)) * cam.fx + 1;
      int x0 = std::max(0, (int)std::floor((u - r) / 8)), x1 = std::min(tw - 1, (int)std::floor((u + r) / 8)), y0 = std::max(0, (int)std::floor((v - r) / 8)), y1 = std::min(th - 1, (int)std::floor((v + r) / 8));
      for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) { Vec2f& q = R[y * tw + x]; q.x() = std::min(q.x(), c.z() - rad); q.y() = std::max(q.y(), c.z() + rad); }
    }
  });
  for (int p = 1; p < parts; p++) for (size_t i = 0; i < pr[0].size(); i++) { pr[0][i].x() = std::min(pr[0][i].x(), pr[p][i].x()); pr[0][i].y() = std::max(pr[0][i].y(), pr[p][i].y()); }
  const float iv = 1.f / voxel_, mw = minWeight * 16;
  std::atomic<size_t> hits{0};
  parallelFor(h, 4, [&](size_t yy) {
    Sampler S(*this);
    int y = (int)yy;
    size_t cnt = 0;
    for (int x = 0; x < w; x++) {
      out.n.at(x, y).setZero();
      out.gray.at(x, y) = 0;
      Vec2f rg = pr[0][(y / 8) * tw + x / 8];
      float z = std::max(rg.x(), zMin), ze = std::min(rg.y(), zMax);
      if (z >= ze) continue;
      Vec3f dc((x - cam.cx) / cam.fx, (y - cam.cy) / cam.fy, 1);
      Vec3f d = T.linear() * dc * iv, o = T.translation() * iv;   // in Voxeln je mm z
      float len = dc.norm() * iv;                                 // Voxel je mm z
      float prevS = -2, prevZ = z;
      const float skip = 4.f / len, near = 0.75f / len;
      while (z < ze) {
        Vec3f g = o + d * z;
        const Voxel* q = S.voxel((int)std::lround(g.x()), (int)std::lround(g.y()), (int)std::lround(g.z()));
        if (!q || q->w < mw) { z += S.lb ? near : skip; prevS = -2; continue; }
        float s = q->sdf * kS;
        if (s < 0) {
          if (prevS <= 0) { prevS = s; prevZ = z; z += near; if (prevS < 0 && s < -0.9f) z += near; continue; }   // Rückseite
          // Nulldurchgang zwischen prevZ und z: trilinear verfeinern
          float a, b, z0 = prevZ, z1 = z;
          if (!S.tri(o + d * z0, a, 1) || !S.tri(o + d * z1, b, 1)) { prevS = s; prevZ = z; z += near; continue; }
          for (int it = 0; it < 3 && !(a > 0 && b < 0); it++) { if (a <= 0) { z0 -= near; if (!S.tri(o + d * z0, a, 1)) break; } if (b >= 0) { z1 += near; if (!S.tri(o + d * z1, b, 1)) break; } }
          if (!(a > 0 && b < 0)) { prevS = s; prevZ = z; z += near; continue; }
          float zz = z0;
          for (int it = 0; it < 2; it++) { zz = z0 + (z1 - z0) * a / (a - b); float m; if (!S.tri(o + d * zz, m, 1)) break; if (m > 0) { z0 = zz; a = m; } else { z1 = zz; b = m; } if (a - b < 1e-6f) break; }
          zz = z0 + (z1 - z0) * a / std::max(1e-6f, a - b);
          Vec3f gp = o + d * zz, n;
          if (S.grad(gp, n, 1) && n.dot(d) < 0) {
            out.v.at(x, y) = gp * voxel_;
            out.n.at(x, y) = n;
            const VoxelColor* c = nullptr;
            if (S.voxel((int)std::lround(gp.x()), (int)std::lround(gp.y()), (int)std::lround(gp.z()), &c) && c->w) out.gray.at(x, y) = (uint8_t)std::max(1, (c->r * 77 + c->g * 150 + c->b * 29) >> 8);
            cnt++;
          }
          break;
        }
        prevS = s; prevZ = z;
        z += std::max(near, s * trunc_ * 0.75f / (len * voxel_));
      }
    }
    hits += cnt;
  });
  out.hits = hits;
}

// ---- Marching Cubes ---------------------------------------------------------------------------
namespace {
/// Sammelt den Block und seine +x/+y/+z-Nachbarn (für 9³ Ecken).
struct Hood {
  const Block* b[8];
  Hood(const TsdfVolume& V, const Block& a) { for (int k = 0; k < 8; k++) b[k] = k ? V.find(a.key + Vec3i(k & 1, k >> 1 & 1, k >> 2)) : &a; }
  const Block* at(int& x, int& y, int& z) const { int k = (x >> 3) | (y >> 3) << 1 | (z >> 3) << 2; x &= 7; y &= 7; z &= 7; return b[k]; }
  bool get(int x, int y, int z, float& s, const VoxelColor** c, float mw) const {
    const Block* q = at(x, y, z);
    if (!q) return false;
    int i = vi(x, y, z);
    if (q->v[i].w < mw) return false;
    s = q->v[i].sdf;
    if (c) *c = &q->c[i];
    return true;
  }
};
Rgba mix(const VoxelColor* a, const VoxelColor* b, float t) {
  if (!a->w && !b->w) return {190, 190, 190, 0};
  if (!a->w) return {b->r, b->g, b->b, 255};
  if (!b->w) return {a->r, a->g, a->b, 255};
  auto m = [&](int p, int q) { return (uint8_t)std::lround(p + (q - p) * t); };
  return {m(a->r, b->r), m(a->g, b->g), m(a->b, b->b), 255};
}
}  // namespace

Mesh TsdfVolume::extractMesh(float minWeight, bool color, const Progress& prog) const {
  const McTable& T = McTable::get();
  const float mw = minWeight * 16;
  const size_t nb = blocks_.size();
  struct Bits { uint64_t m[24]; uint32_t base; };   // je Achse 512 Kantenbits
  std::vector<Bits> bits(nb);
  std::vector<uint32_t> cnt(nb + 1, 0);
  // 1. Durchgang: gültige Würfel -> benutzte Kanten. Kanten zählen nur, wenn mindestens ein vollständiger Würfel sie nutzt.
  parallelFor(nb, 32, [&](size_t i) { memset(&bits[i], 0, sizeof(Bits)); });
  auto cubes = [&](size_t i, auto&& fn) {
    const Block& B = *blocks_[i];
    Hood H(*this, B);
    for (int z = 0; z < 8; z++) for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
      float s[8]; int m = 0; bool ok = true;
      for (int k = 0; k < 8 && ok; k++) { ok = H.get(x + (k & 1), y + (k >> 1 & 1), z + (k >> 2), s[k], nullptr, mw); if (ok && s[k] < 0) m |= 1 << k; }
      if (!ok || m == 0 || m == 255) continue;
      fn(x, y, z, m, s, H);
    }
  };
  std::vector<int32_t> nbr(nb * 8);
  parallelFor(nb, 64, [&](size_t i) { for (int k = 0; k < 8; k++) nbr[i * 8 + k] = lookup(pack(blocks_[i]->key + Vec3i(k & 1, k >> 1 & 1, k >> 2))); });
  report(prog, 0.05f, "Oberfläche suchen");
  parallelFor(nb, 16, [&](size_t i) {
    cubes(i, [&](int x, int y, int z, int m, const float*, const Hood&) {
      for (int t = 0; t < T.n[m] * 3; t++) {
        int e = T.tri[m][t], c = T.start[e], ex = x + (c & 1), ey = y + (c >> 1 & 1), ez = z + (c >> 2);
        int32_t bi = nbr[i * 8 + ((ex >> 3) | (ey >> 3) << 1 | (ez >> 3) << 2)];
        int v = vi(ex & 7, ey & 7, ez & 7) + 512 * T.axis[e];
        __atomic_fetch_or(&bits[bi].m[v >> 6], 1ull << (v & 63), __ATOMIC_RELAXED);      // std::atomic_ref fehlt in der NDK-Bibliothek
      }
    });
  });
  size_t total = 0;
  for (size_t i = 0; i < nb; i++) { bits[i].base = (uint32_t)total; for (uint64_t q : bits[i].m) total += __builtin_popcountll(q); }
  Mesh M;
  M.V.resize(total); M.N.resize(total);
  if (color) M.C.resize(total);
  report(prog, 0.4f, "Punkte berechnen");
  parallelFor(nb, 16, [&](size_t i) {
    const Block& B = *blocks_[i];
    Hood H(*this, B);
    Sampler S(*this);
    uint32_t id = bits[i].base;
    Vec3f o = B.key.cast<float>() * 8;
    for (int w = 0; w < 24; w++) for (uint64_t q = bits[i].m[w]; q; q &= q - 1, id++) {
      int v = w * 64 + __builtin_ctzll(q), a = v >> 9, x = v & 7, y = v >> 3 & 7, z = v >> 6 & 7;
      float s0 = 0, s1 = 0; const VoxelColor *c0 = nullptr, *c1 = nullptr;
      H.get(x, y, z, s0, &c0, 0);
      H.get(x + (a == 0), y + (a == 1), z + (a == 2), s1, &c1, 0);
      float t = std::clamp(s0 / (s0 - s1), 0.02f, 0.98f);
      Vec3f g = o + Vec3f(x, y, z);
      g[a] += t;
      M.V[id] = g * voxel_;
      Vec3f n;
      M.N[id] = S.grad(g, n, 1) ? n : Vec3f(Vec3f::Zero());
      if (color) M.C[id] = c0 && c1 ? mix(c0, c1, t) : Rgba{190, 190, 190, 0};
    }
  });
  report(prog, 0.65f, "Dreiecke verbinden");
  auto vid = [&](size_t i, int ex, int ey, int ez, int a) {
    int32_t bi = nbr[i * 8 + ((ex >> 3) | (ey >> 3) << 1 | (ez >> 3) << 2)];
    int v = vi(ex & 7, ey & 7, ez & 7) + 512 * a;
    const Bits& b = bits[bi];
    uint32_t r = b.base;
    for (int k = 0; k < (v >> 6); k++) r += __builtin_popcountll(b.m[k]);
    return (int)(r + __builtin_popcountll(b.m[v >> 6] & ((1ull << (v & 63)) - 1)));
  };
  std::vector<std::vector<Vec3i>> out(nb / 64 + 1);
  parallelFor(out.size(), 1, [&](size_t g) {
    for (size_t i = g * 64; i < std::min(nb, (g + 1) * 64); i++)
      cubes(i, [&](int x, int y, int z, int m, const float*, const Hood&) {
        for (int t = 0; t < T.n[m]; t++) {
          Vec3i f;
          for (int k = 0; k < 3; k++) { int e = T.tri[m][t * 3 + k], c = T.start[e]; f[k] = vid(i, x + (c & 1), y + (c >> 1 & 1), z + (c >> 2), T.axis[e]); }
          out[g].push_back(f);
        }
      });
  });
  size_t nf = 0;
  std::vector<size_t> off(out.size());
  for (size_t g = 0; g < out.size(); g++) { off[g] = nf; nf += out[g].size(); }
  M.F.resize(nf);
  parallelFor(out.size(), 4, [&](size_t g) { std::copy(out[g].begin(), out[g].end(), M.F.begin() + off[g]); });
  // fehlende Normalen (Volumenrand) aus den Dreiecken
  std::vector<uint8_t> miss(total, 0);
  bool any = false;
  for (size_t i = 0; i < total; i++) if (M.N[i].squaredNorm() < 0.5f) { miss[i] = 1; any = true; }
  if (any) {
    for (auto& f : M.F) if (miss[f[0]] || miss[f[1]] || miss[f[2]]) { Vec3f n = (M.V[f[1]] - M.V[f[0]]).cross(M.V[f[2]] - M.V[f[0]]); for (int k = 0; k < 3; k++) if (miss[f[k]]) M.N[f[k]] += n; }
    for (size_t i = 0; i < total; i++) if (miss[i]) M.N[i].normalize();
  }
  report(prog, 1, "Netz fertig");
  return M;
}

PointCloud TsdfVolume::extractPoints(float minWeight, bool color, const Progress& prog) const {
  const float mw = minWeight * 16;
  const size_t nb = blocks_.size();
  std::vector<PointCloud> part(nb / 64 + 1);
  report(prog, 0.1f, "Punktwolke erzeugen");
  parallelFor(part.size(), 1, [&](size_t g) {
    Sampler S(*this);
    PointCloud& P = part[g];
    for (size_t i = g * 64; i < std::min(nb, (g + 1) * 64); i++) {
      const Block& B = *blocks_[i];
      Hood H(*this, B);
      Vec3f o = B.key.cast<float>() * 8;
      for (int z = 0; z < 8; z++) for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
        float s0; const VoxelColor *c0, *c1;
        if (!H.get(x, y, z, s0, &c0, mw) || std::abs(s0) > 32000) continue;
        for (int a = 0; a < 3; a++) {
          float s1;
          if (!H.get(x + (a == 0), y + (a == 1), z + (a == 2), s1, &c1, mw) || (s0 < 0) == (s1 < 0) || std::abs(s1) > 32000) continue;
          float t = s0 / (s0 - s1);
          Vec3f p = o + Vec3f(x, y, z), n;
          p[a] += t;
          if (!S.grad(p, n, 1)) continue;
          // nur die Kante, die am ehesten in Normalenrichtung liegt -> gleichmässige Dichte
          if (std::fabs(n[a]) < 0.5f) continue;
          P.P.push_back(p * voxel_);
          P.N.push_back(n);
          if (color) P.C.push_back(mix(c0, c1, t));
          P.conf.push_back(B.v[vi(x, y, z)].w / 16.f);
        }
      }
    }
  });
  PointCloud R;
  size_t n = 0;
  for (auto& p : part) n += p.size();
  R.P.reserve(n); R.N.reserve(n); R.conf.reserve(n);
  if (color) R.C.reserve(n);
  for (auto& p : part) {
    R.P.insert(R.P.end(), p.P.begin(), p.P.end()); R.N.insert(R.N.end(), p.N.begin(), p.N.end());
    R.C.insert(R.C.end(), p.C.begin(), p.C.end()); R.conf.insert(R.conf.end(), p.conf.begin(), p.conf.end());
  }
  report(prog, 1, "Punktwolke fertig");
  return R;
}

// ---- Live-Netz --------------------------------------------------------------------------------
void LiveMesh::clear() { std::lock_guard<std::mutex> l(mu_); chunks_.clear(); version_ = 0; lastFrame_ = 0; tris_ = 0; epoch_++; }
BBox LiveMesh::bounds() const { std::lock_guard<std::mutex> l(mu_); BBox b; for (auto& c : chunks_) if (!c.second.v.empty()) { b.add(c.second.lo); b.add(c.second.hi); } return b; }

int LiveMesh::update(const TsdfVolume& V, float minWeight, int budget) {
  struct Item { uint64_t key; Vec3i c; uint32_t touched; std::vector<const Block*> blocks; };
  std::unordered_map<uint64_t, size_t> map;
  std::vector<Item> items;
  auto key = [](const Vec3i& c) { return (uint64_t)(c.x() + (1 << 18)) << 40 | (uint64_t)(c.y() + (1 << 18)) << 20 | (uint64_t)(c.z() + (1 << 18)); };
  // Kacheln mit neuen Daten (ein veränderter Block betrifft auch die Kachel links/unten/vorn davon)
  for (auto& b : V.blocks()) {
    Vec3i c(b->key.x() >> 2, b->key.y() >> 2, b->key.z() >> 2);
    uint64_t k = key(c);
    auto it = map.find(k);
    if (it == map.end()) { it = map.emplace(k, items.size()).first; items.push_back({k, c, 0, {}}); }
    Item& i = items[it->second];
    i.touched = std::max(i.touched, b->touched);
    i.blocks.push_back(b.get());
  }
  // Würfel am Kachelrand greifen auf den +x/+y/+z-Nachbarn zu: dessen Änderung betrifft auch diese Kachel
  for (auto& b : V.blocks()) {
    int e = ((b->key.x() & 3) == 0) | ((b->key.y() & 3) == 0) << 1 | ((b->key.z() & 3) == 0) << 2;
    if (!e) continue;
    for (int k = 1; k < 8; k++) if ((k & e) == k) {
      auto it = map.find(key(Vec3i((b->key.x() - (k & 1)) >> 2, (b->key.y() - (k >> 1 & 1)) >> 2, (b->key.z() - (k >> 2)) >> 2)));
      if (it != map.end()) items[it->second].touched = std::max(items[it->second].touched, b->touched);
    }
  }
  std::vector<size_t> todo;
  {
    std::lock_guard<std::mutex> l(mu_);
    for (size_t i = 0; i < items.size(); i++) { auto it = chunks_.find(items[i].key); if (it == chunks_.end() || it->second.built < items[i].touched) todo.push_back(i); }
    // am längsten veraltete zuerst
    std::sort(todo.begin(), todo.end(), [&](size_t a, size_t b) { auto age = [&](size_t i) { auto it = chunks_.find(items[i].key); return it == chunks_.end() ? 0u : it->second.built; }; uint32_t x = age(a), y = age(b); return x != y ? x < y : items[a].touched > items[b].touched; });
  }
  if ((int)todo.size() > budget) todo.resize(budget);
  const McTable& T = McTable::get();
  const float mw = minWeight * 16, vox = V.voxel();
  parallelFor(todo.size(), 1, [&](size_t ti) {
    Item& it = items[todo[ti]];
    std::vector<LiveVertex> out;
    BBox bb;
    for (const Block* b : it.blocks) {
      Hood H(V, *b);
      Vec3f o = b->key.cast<float>() * 8;
      for (int z = 0; z < 8; z++) for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
        float s[8]; const VoxelColor* c[8]; int m = 0; bool ok = true;
        for (int k = 0; k < 8 && ok; k++) { ok = H.get(x + (k & 1), y + (k >> 1 & 1), z + (k >> 2), s[k], &c[k], mw); if (ok && s[k] < 0) m |= 1 << k; }
        if (!ok || m == 0 || m == 255) continue;
        // Gradient des Würfels als Normale
        Vec3f g(s[1] + s[3] + s[5] + s[7] - s[0] - s[2] - s[4] - s[6], s[2] + s[3] + s[6] + s[7] - s[0] - s[1] - s[4] - s[5], s[4] + s[5] + s[6] + s[7] - s[0] - s[1] - s[2] - s[3]);
        float gl = g.norm();
        if (gl > 0) g /= gl;
        for (int t = 0; t < T.n[m] * 3; t++) {
          int e = T.tri[m][t], a = T.start[e], d = a | 1 << T.axis[e];
          float f = s[a] / (s[a] - s[d]);
          Vec3f p = o + Vec3f(x + (a & 1), y + (a >> 1 & 1), z + (a >> 2));
          p[T.axis[e]] += f;
          p *= vox;
          Rgba col = mix(c[a], c[d], f);
          out.push_back({{p.x(), p.y(), p.z()}, {(int8_t)(g.x() * 127), (int8_t)(g.y() * 127), (int8_t)(g.z() * 127), 0}, {col[0], col[1], col[2], col[3]}});
          bb.add(p);
        }
      }
    }
    std::lock_guard<std::mutex> l(mu_);
    LiveChunk& ch = chunks_[it.key];
    tris_ += out.size() / 3 - ch.v.size() / 3;
    ch.v = std::move(out);
    ch.version = ++version_;
    ch.built = it.touched;
    ch.lo = bb.lo; ch.hi = bb.hi;
  });
  return (int)todo.size();
}
uint32_t LiveMesh::forChanged(uint32_t since, const std::function<void(uint64_t, const LiveChunk&)>& fn) const {
  std::lock_guard<std::mutex> l(mu_);
  for (auto& c : chunks_) if (c.second.version > since) fn(c.first, c.second);
  return version_;
}
}  // namespace scany
