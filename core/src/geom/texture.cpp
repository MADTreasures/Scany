// Texturierung: Ansichtsauswahl je Dreieck, Kartenbildung, Atlas, Nahtausgleich.
#include "geom/texture.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

#include "base/log.h"
#include "base/parallel.h"

namespace scany {
namespace {
constexpr int K = 8;        // Kandidaten-Ansichten je Dreieck
constexpr int PAD = 3;      // Rand um jede Karte (Pixel)

struct Cands {
  std::array<int16_t, K> v;
  std::array<float, K> s;
};

// Nachbardreieck je Kante (v_k, v_k+1), -1 = Rand. Bei nicht-mannigfaltigen Kanten nur ein Partner.
std::vector<int> faceAdjacency(const Mesh& m) {
  const size_t nf = m.F.size(), nv = m.V.size();
  std::vector<uint32_t> start(nv + 1, 0), item(3 * nf);
  for (auto& f : m.F) for (int k = 0; k < 3; k++) start[std::min(f[k], f[(k + 1) % 3]) + 1]++;
  for (size_t i = 0; i < nv; i++) start[i + 1] += start[i];
  {
    std::vector<uint32_t> pos(start.begin(), start.end() - 1);
    for (size_t i = 0; i < nf; i++) for (int k = 0; k < 3; k++) item[pos[std::min(m.F[i][k], m.F[i][(k + 1) % 3])]++] = (uint32_t)(3 * i + k);
  }
  std::vector<int> adj(3 * nf, -1);
  parallelFor(nv, 2048, [&](size_t v) {
    for (uint32_t a = start[v]; a < start[v + 1]; a++) {
      const uint32_t ha = item[a];
      if (adj[ha] >= 0) continue;
      const Vec3i& fa = m.F[ha / 3];
      const int ma = std::max(fa[ha % 3], fa[(ha % 3 + 1) % 3]);
      for (uint32_t b = a + 1; b < start[v + 1]; b++) {
        const uint32_t hb = item[b];
        if (adj[hb] >= 0 || hb / 3 == ha / 3) continue;
        const Vec3i& fb = m.F[hb / 3];
        if (std::max(fb[hb % 3], fb[(hb % 3 + 1) % 3]) != ma) continue;
        adj[ha] = (int)(hb / 3);
        adj[hb] = (int)(ha / 3);
        break;
      }
    }
  });
  return adj;
}

inline Vec3f project(const TextureViewInfo& w, const Vec3f& p) {
  const Vec3f q = w.camFromModel * p;
  if (!(q.z() > 1e-3f)) return Vec3f(0, 0, -1);
  return Vec3f(w.fx * q.x() / q.z() + w.cx, w.fy * q.y() / q.z() + w.cy, q.z());
}

// Alle in Ansicht w sichtbaren Dreiecke mit Bewertung (Fläche in Pixeln × Blickwinkel × Schärfe)
void scoreView(const Mesh& m, const TextureViewInfo& w, std::vector<std::pair<int, float>>& out) {
  out.clear();
  if (w.w < 8 || w.h < 8 || !(w.fx > 0) || !(w.fy > 0) || !w.camFromModel.matrix().allFinite()) return;
  const float s = std::min(1.f, 640.f / std::max(w.w, w.h));
  const int W = std::max(4, (int)std::lround(w.w * s)), H = std::max(4, (int)std::lround(w.h * s));
  std::vector<Vec3f> q(m.V.size());
  for (size_t i = 0; i < m.V.size(); i++) q[i] = project(w, m.V[i]);
  std::vector<float> iz((size_t)W * H, 0.f);  // 1/z, größter Wert = vorderste Fläche
  auto rx = [&](float x) { return (x + 0.5f) * s - 0.5f; };
  for (auto& f : m.F) {
    const Vec3f &a = q[f[0]], &b = q[f[1]], &c = q[f[2]];
    if (a.z() < 0 || b.z() < 0 || c.z() < 0) continue;
    const float ax = rx(a.x()), ay = rx(a.y()), bx = rx(b.x()), by = rx(b.y()), cx = rx(c.x()), cy = rx(c.y());
    const float fx0 = std::max(0.f, std::ceil(std::min({ax, bx, cx}))), fx1 = std::min(W - 1.f, std::floor(std::max({ax, bx, cx})));
    const float fy0 = std::max(0.f, std::ceil(std::min({ay, by, cy}))), fy1 = std::min(H - 1.f, std::floor(std::max({ay, by, cy})));
    if (!(fx0 <= fx1) || !(fy0 <= fy1)) continue;
    const float det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
    if (std::fabs(det) < 1e-9f) continue;
    const float id = 1.f / det, za = 1.f / a.z(), zb = 1.f / b.z(), zc = 1.f / c.z();
    for (int y = (int)fy0; y <= (int)fy1; y++) {
      float* row = &iz[(size_t)y * W];
      for (int x = (int)fx0; x <= (int)fx1; x++) {
        const float v = ((x - ax) * (cy - ay) - (cx - ax) * (y - ay)) * id;
        const float u = ((bx - ax) * (y - ay) - (x - ax) * (by - ay)) * id;
        if (v < -1e-4f || u < -1e-4f || u + v > 1.0002f) continue;
        const float z = za + v * (zb - za) + u * (zc - za);
        if (z > row[x]) row[x] = z;
      }
    }
  }
  const Vec3f eye = w.camFromModel.inverse().translation();
  const float fp = 1.f / (std::min(w.fx, w.fy) * s);  // Pixelbreite bei z = 1
  auto minDepth = [&](float x, float y) {
    const int ix = (int)std::lround(rx(x)), iy = (int)std::lround(rx(y));
    float best = 0;
    for (int yy = std::max(0, iy - 1); yy <= std::min(H - 1, iy + 1); yy++)
      for (int xx = std::max(0, ix - 1); xx <= std::min(W - 1, ix + 1); xx++) best = std::max(best, iz[(size_t)yy * W + xx]);
    return best > 0 ? 1.f / best : 1e30f;
  };
  for (size_t i = 0; i < m.F.size(); i++) {
    const Vec3i& f = m.F[i];
    const Vec3f &a = q[f[0]], &b = q[f[1]], &c = q[f[2]];
    if (a.z() < 0 || b.z() < 0 || c.z() < 0) continue;
    if (std::min({a.x(), b.x(), c.x()}) < 1 || std::max({a.x(), b.x(), c.x()}) > w.w - 2 || std::min({a.y(), b.y(), c.y()}) < 1 ||
        std::max({a.y(), b.y(), c.y()}) > w.h - 2) continue;
    const Vec3f n = (m.V[f[1]] - m.V[f[0]]).cross(m.V[f[2]] - m.V[f[0]]);
    const Vec3f ctr = (m.V[f[0]] + m.V[f[1]] + m.V[f[2]]) / 3.f, dir = eye - ctr;
    const float ln = n.norm(), ld = dir.norm();
    if (!(ln > 0) || !(ld > 0)) continue;
    const float cs = n.dot(dir) / (ln * ld);
    if (cs < 0.12f) continue;
    const float tn = std::sqrt(std::max(0.f, 1 - cs * cs)) / cs;
    bool vis = true;
    for (int k = 0; k < 4 && vis; k++) {
      const Vec3f p = k < 3 ? Vec3f(q[f[k]] * 0.98f + (a + b + c) * (0.02f / 3)) : Vec3f((a + b + c) / 3.f);
      const float tol = p.z() * (fp * (2.5f + 2.5f * tn) + 0.002f);
      if (p.z() > minDepth(p.x(), p.y()) + tol) vis = false;
    }
    if (!vis) continue;
    const float area = 0.5f * std::fabs((b.x() - a.x()) * (c.y() - a.y()) - (c.x() - a.x()) * (b.y() - a.y()));
    out.push_back({(int)i, (area + 1e-4f) * cs * std::max(1e-3f, w.sharpness)});
  }
}

struct Chart {
  int view = -1;
  int f0 = 0, f1 = 0;             // Bereich in der nach Karten sortierten Dreiecksliste
  float x0 = 1e30f, y0 = 1e30f, x1 = -1e30f, y1 = -1e30f;  // Bildausschnitt
  int ox = 0, oy = 0, w = 0, h = 0;                       // Lage im Atlas (inkl. Rand)
};

// Regal-Packung (First Fit, Höhe absteigend). Rückgabe: benötigte Höhe, -1 = passt nicht in Breite W / Höhe maxH
int packShelves(std::vector<Chart>& ch, const std::vector<int>& order, int W, int maxH) {
  struct Shelf { int y, h, x; };
  std::vector<Shelf> sh;
  int H = 0;
  size_t firstOpen = 0;
  for (int i : order) {
    Chart& c = ch[i];
    if (c.w > W) return -1;
    bool ok = false;
    while (firstOpen < sh.size() && W - sh[firstOpen].x < 2 * PAD + 2) firstOpen++;
    for (size_t s = firstOpen; s < sh.size(); s++) {
      if (sh[s].x + c.w > W || c.h > sh[s].h) continue;
      c.ox = sh[s].x; c.oy = sh[s].y;
      sh[s].x += c.w;
      ok = true;
      break;
    }
    if (ok) continue;
    if (H + c.h > maxH) return -1;
    c.ox = 0; c.oy = H;
    sh.push_back({H, c.h, c.w});
    H += c.h;
  }
  return H;
}

ImageU8 halve(const ImageU8& a) {
  ImageU8 b(std::max(1, a.w / 2), std::max(1, a.h / 2), 3);
  parallelFor(b.h, 16, [&](size_t y) {
    const uint8_t* r0 = a.row((int)y * 2);
    const uint8_t* r1 = a.row(std::min(a.h - 1, (int)y * 2 + 1));
    uint8_t* d = b.row((int)y);
    for (int x = 0; x < b.w; x++)
      for (int c = 0; c < 3; c++) {
        const int x1 = std::min(a.w - 1, 2 * x + 1);
        d[3 * x + c] = (uint8_t)((r0[6 * x + c] + r0[3 * x1 + c] + r1[6 * x + c] + r1[3 * x1 + c] + 2) >> 2);
      }
  });
  return b;
}

inline Vec3f bilinear(const ImageU8& im, float x, float y) {
  x = std::clamp(x, 0.f, im.w - 1.f);
  y = std::clamp(y, 0.f, im.h - 1.f);
  const int x0 = std::min((int)x, std::max(0, im.w - 2)), y0 = std::min((int)y, std::max(0, im.h - 2));
  const int x1 = std::min(x0 + 1, im.w - 1), y1 = std::min(y0 + 1, im.h - 1);
  const float fx = x - x0, fy = y - y0;
  const uint8_t *a = im.row(y0) + 3 * x0, *b = im.row(y0) + 3 * x1, *c = im.row(y1) + 3 * x0, *d = im.row(y1) + 3 * x1;
  Vec3f r;
  for (int k = 0; k < 3; k++) r[k] = (a[k] * (1 - fx) + b[k] * fx) * (1 - fy) + (c[k] * (1 - fx) + d[k] * fx) * fy;
  return r;
}
inline uint8_t u8(float v) { return (uint8_t)std::clamp(v + 0.5f, 0.f, 255.f); }

// Leere Atlasbereiche weich auffüllen (Push-Pull), damit verkleinerte Darstellungen keine dunklen Ränder zeigen
void pushPull(ImageU8& im, std::vector<uint8_t>& mask) {
  struct Lvl { ImageU8 im; std::vector<uint8_t> m; };
  std::vector<Lvl> l;
  l.reserve(16);  // Zeiger auf Stufen bleiben gültig
  const ImageU8* a = &im;
  const std::vector<uint8_t>* am = &mask;
  while (a->w > 1 || a->h > 1) {
    Lvl n;
    n.im = ImageU8((a->w + 1) / 2, (a->h + 1) / 2, 3);
    n.m.assign((size_t)n.im.w * n.im.h, 0);
    parallelFor(n.im.h, 16, [&](size_t y) {
      for (int x = 0; x < n.im.w; x++) {
        int s[3] = {0, 0, 0}, c = 0;
        for (int dy = 0; dy < 2; dy++) for (int dx = 0; dx < 2; dx++) {
          const int xx = 2 * x + dx, yy = 2 * (int)y + dy;
          if (xx >= a->w || yy >= a->h || !(*am)[(size_t)yy * a->w + xx]) continue;
          const uint8_t* p = a->row(yy) + 3 * xx;
          s[0] += p[0]; s[1] += p[1]; s[2] += p[2]; c++;
        }
        if (!c) continue;
        uint8_t* d = n.im.row((int)y) + 3 * x;
        for (int k = 0; k < 3; k++) d[k] = (uint8_t)(s[k] / c);
        n.m[y * n.im.w + x] = 1;
      }
    });
    l.push_back(std::move(n));
    a = &l.back().im;
    am = &l.back().m;
    if (l.size() > 14) break;
  }
  for (int i = (int)l.size() - 1; i >= 0; i--) {
    ImageU8& f = i ? l[i - 1].im : im;
    std::vector<uint8_t>& fm = i ? l[i - 1].m : mask;
    const Lvl& c = l[i];
    parallelFor(f.h, 16, [&](size_t y) {
      uint8_t* d = f.row((int)y);
      const uint8_t* s = c.im.row((int)y / 2);
      for (int x = 0; x < f.w; x++) {
        if (fm[y * f.w + x]) continue;
        for (int k = 0; k < 3; k++) d[3 * x + k] = s[3 * (x / 2) + k];
      }
    });
  }
}
}  // namespace

void textureMesh(Mesh& m, const std::vector<TextureViewInfo>& views, const std::function<ImageU8(int)>& loadRgb,
                 const TextureOptions& o, const Progress& p) {
  if (m.empty()) throw Error("Texturieren: Das Netz ist leer.");
  if (views.empty() || !loadRgb) throw Error("Texturieren: Es sind keine Farbbilder vorhanden.");
  const int nf = (int)m.F.size(), nv = (int)m.V.size(), nView = (int)views.size();
  const int maxSize = std::clamp(o.maxSize, 64, 16384);

  // ---- 1. Sichtbarkeit und Bewertung -------------------------------------------------------
  report(p, 0, "Sichtbarkeit wird berechnet");
  Cands init;
  init.v.fill(-1);
  init.s.fill(0);
  std::vector<Cands> cand(nf, init);
  {
    const int batch = std::max(1, threadCount());
    std::vector<std::vector<std::pair<int, float>>> res(batch);
    for (int v0 = 0; v0 < nView; v0 += batch) {
      report(p, 0.35f * v0 / nView, "Sichtbarkeit wird berechnet");
      const int cnt = std::min(batch, nView - v0);
      parallelFor(cnt, 1, [&](size_t k) { scoreView(m, views[v0 + k], res[k]); });
      for (int k = 0; k < cnt; k++)
        for (auto& [f, s] : res[k]) {
          Cands& c = cand[f];
          if (s <= c.s[K - 1]) continue;
          int q = K - 1;
          while (q > 0 && c.s[q - 1] < s) { c.s[q] = c.s[q - 1]; c.v[q] = c.v[q - 1]; q--; }
          c.s[q] = s;
          c.v[q] = (int16_t)(v0 + k);
        }
    }
  }
  report(p, 0.36f, "Bilder werden den Flächen zugeordnet");

  // ---- 2. Zuordnung glätten ----------------------------------------------------------------
  const std::vector<int> adj = faceAdjacency(m);
  std::vector<int> label(nf);
  for (int i = 0; i < nf; i++) label[i] = cand[i].v[0];
  auto dataCost = [&](int f, int l) {
    const Cands& c = cand[f];
    for (int k = 0; k < K && c.v[k] >= 0; k++) if (c.v[k] == l) return 1.f - c.s[k] / c.s[0];
    return 1e9f;
  };
  for (int it = 0; it < 12; it++) {
    size_t changed = 0;
    const float lam = it < 6 ? 0.25f : 0.45f;
    for (int i0 = 0; i0 < nf; i0++) {
      const int i = (it & 1) ? nf - 1 - i0 : i0;
      const int cur = label[i];
      if (cur < 0) continue;
      int nl[3];
      for (int k = 0; k < 3; k++) nl[k] = adj[3 * i + k] >= 0 ? label[adj[3 * i + k]] : -1;
      if (nl[0] == cur && nl[1] == cur && nl[2] == cur) continue;
      auto energy = [&](int l) {
        float e = dataCost(i, l);
        for (int k = 0; k < 3; k++) if (nl[k] >= 0 && nl[k] != l) e += lam;
        return e;
      };
      int bl = cur;
      float be = energy(cur) - 1e-6f;
      auto tryL = [&](int l) { if (l < 0 || l == bl) return; const float e = energy(l); if (e < be) { be = e; bl = l; } };
      tryL(cand[i].v[0]);
      for (int k = 0; k < 3; k++) tryL(nl[k]);
      if (bl != cur) { label[i] = bl; changed++; }
    }
    if (changed < (size_t)nf / 5000 && it >= 6) break;
  }
  // Zusammenhängende Karten; kleine Karten an Nachbarn abgeben
  std::vector<int> comp(nf), order;
  std::vector<int> compStart;
  auto components = [&]() {
    std::fill(comp.begin(), comp.end(), -1);
    order.clear();
    order.reserve(nf);
    compStart.clear();
    for (int s = 0; s < nf; s++) {
      if (comp[s] >= 0) continue;
      const int id = (int)compStart.size();
      compStart.push_back((int)order.size());
      comp[s] = id;
      order.push_back(s);
      for (size_t h = order.size() - 1; h < order.size(); h++) {
        const int f = order[h];
        for (int k = 0; k < 3; k++) {
          const int g = adj[3 * f + k];
          if (g >= 0 && comp[g] < 0 && label[g] == label[f]) { comp[g] = id; order.push_back(g); }
        }
      }
    }
    compStart.push_back(nf);
  };
  for (int pass = 0; pass < 6; pass++) {
    components();
    const int nc = (int)compStart.size() - 1;
    std::vector<int> byS(nc);
    std::iota(byS.begin(), byS.end(), 0);
    std::sort(byS.begin(), byS.end(), [&](int a, int b) { return compStart[a + 1] - compStart[a] < compStart[b + 1] - compStart[b]; });
    size_t changed = 0;
    std::vector<std::pair<int, int>> nb;  // (Ansicht, gemeinsame Kanten)
    for (int c : byS) {
      const int a = compStart[c], b = compStart[c + 1], l0 = label[order[a]];
      if (l0 < 0) continue;
      if (b - a > 4000) break;
      nb.clear();
      for (int q = a; q < b; q++)
        for (int k = 0; k < 3; k++) {
          const int g = adj[3 * order[q] + k];
          if (g < 0 || label[g] < 0 || label[g] == l0) continue;
          auto it = std::find_if(nb.begin(), nb.end(), [&](auto& x) { return x.first == label[g]; });
          if (it == nb.end()) nb.push_back({label[g], 1}); else it->second++;
        }
      if (nb.empty()) continue;
      int bl = -1;
      float best = 0;
      const float edgeW = b - a < 40 ? 3.f : 1.f;  // winzige Karten kosten viel Atlasrand
      for (auto& [l, e] : nb) {
        float d = -edgeW * e;
        for (int q = a; q < b && d < best; q++) d += dataCost(order[q], l) - dataCost(order[q], l0);
        if (d < best) { best = d; bl = l; }
      }
      if (bl >= 0) { for (int q = a; q < b; q++) label[order[q]] = bl; changed++; }
    }
    if (!changed) break;
  }
  components();
  report(p, 0.42f, "Texturkarten werden angeordnet");

  // ---- 3. Karten + Packung ----------------------------------------------------------------
  std::vector<Chart> ch;
  std::vector<int> chartOf(nf, -1), unseen;
  for (size_t c = 0; c + 1 < compStart.size(); c++) {
    const int a = compStart[c], b = compStart[c + 1], l = label[order[a]];
    if (l < 0) { unseen.insert(unseen.end(), order.begin() + a, order.begin() + b); continue; }
    Chart x;
    x.view = l;
    x.f0 = a; x.f1 = b;
    for (int q = a; q < b; q++) {
      chartOf[order[q]] = (int)ch.size();
      for (int k = 0; k < 3; k++) {
        const Vec3f t = project(views[l], m.V[m.F[order[q]][k]]);
        x.x0 = std::min(x.x0, t.x()); x.x1 = std::max(x.x1, t.x());
        x.y0 = std::min(x.y0, t.y()); x.y1 = std::max(x.y1, t.y());
      }
    }
    ch.push_back(x);
  }
  const int nc = (int)ch.size();
  // Nicht gesehene Dreiecke: kleine Farbzellen (Verlauf aus drei Eckfarben)
  int cell = unseen.size() * 36.0 < 0.2 * maxSize * maxSize ? 6 : 3;
  std::vector<int> ord(nc);
  std::iota(ord.begin(), ord.end(), 0);
  float g = 1;
  for (auto& c : ch) g = std::min(g, (maxSize - 2 * PAD - 2) / std::max({1.f, c.x1 - c.x0, c.y1 - c.y0}));
  int W = 0, H = 0, cellY = 0;
  bool packed = false;
  for (int tries = 0; tries < 120 && !packed; tries++) {
    double A = 0;
    int mw = 4;
    for (auto& c : ch) {
      c.w = (int)std::ceil((c.x1 - c.x0) * g) + 1 + 2 * PAD;
      c.h = (int)std::ceil((c.y1 - c.y0) * g) + 1 + 2 * PAD;
      A += (double)c.w * c.h;
      mw = std::max(mw, c.w);
    }
    const double cellA = (double)unseen.size() * cell * cell;
    if (cellA > 0.9 * maxSize * maxSize && cell == 3) throw Error("Texturieren: Zu viele Flächen ohne Farbbild – bitte das Netz vorher vereinfachen.");
    std::sort(ord.begin(), ord.end(), [&](int a, int b) { return ch[a].h != ch[b].h ? ch[a].h > ch[b].h : (ch[a].w != ch[b].w ? ch[a].w > ch[b].w : a < b); });
    for (double f : {1.06, 1.15, 1.35, 1e9}) {
      W = (int)std::min<double>(maxSize, std::max<double>(mw, std::ceil(std::sqrt((A + cellA) * f))));
      W = std::min(maxSize, (W + 3) / 4 * 4);
      const int perRow = std::max(1, W / cell);
      const int rows = (int)((unseen.size() + perRow - 1) / perRow) * cell;
      const int lim = f > 1e8 ? maxSize : std::min(maxSize, (int)(W * 1.08) + 8);
      if (rows > lim) continue;
      const int hh = packShelves(ch, ord, W, lim - rows);
      if (hh < 0) continue;
      cellY = hh;
      H = std::min(maxSize, (std::max(4, hh + rows) + 3) / 4 * 4);
      packed = true;
      break;
    }
    if (!packed) {
      const double r = std::sqrt(0.9 * ((double)maxSize * maxSize - cellA) / std::max(A, 1.0));
      g *= (float)std::clamp(r, 0.5, 0.95);
      if (cellA > 0.5 * maxSize * maxSize) cell = 3;
    }
  }
  if (!packed) throw Error("Texturieren: Die Textur passt nicht in die gewählte Größe. Bitte eine größere Textur wählen.");

  // ---- 4. Knoten (Eckpunkt, Karte) für den Farbausgleich ----------------------------------
  std::vector<uint32_t> vs(nv + 1, 0), vc(3 * (size_t)nf);
  for (auto& f : m.F) for (int k = 0; k < 3; k++) vs[f[k] + 1]++;
  for (int i = 0; i < nv; i++) vs[i + 1] += vs[i];
  {
    std::vector<uint32_t> pos(vs.begin(), vs.end() - 1);
    for (int i = 0; i < nf; i++) for (int k = 0; k < 3; k++) vc[pos[m.F[i][k]]++] = 3 * i + k;
  }
  std::vector<int> nodeOf(3 * (size_t)nf, -1), nodeV, nodeC;
  nodeV.reserve(nv + nv / 4);
  nodeC.reserve(nv + nv / 4);
  for (int v = 0; v < nv; v++) {
    const int first = (int)nodeV.size();
    for (uint32_t q = vs[v]; q < vs[v + 1]; q++) {
      const int c = chartOf[vc[q] / 3];
      if (c < 0) continue;
      int n = -1;
      for (int j = first; j < (int)nodeV.size(); j++) if (nodeC[j] == c) n = j;
      if (n < 0) { n = (int)nodeV.size(); nodeV.push_back(v); nodeC.push_back(c); }
      nodeOf[vc[q]] = n;
    }
  }
  const int nn = (int)nodeV.size();
  std::vector<Vec3f> nodeCol(nn, Vec3f(Vec3f::Zero())), corr(nn, Vec3f(Vec3f::Zero()));
  struct Seam { int na1, nb1, na2, nb2; Vec3f a1, b1, a2, b2; };  // Kante a-b, Seite 1/2
  std::vector<Seam> seams;
  for (int i = 0; i < nf; i++)
    for (int k = 0; k < 3; k++) {
      const int j = adj[3 * i + k];
      if (j <= i || chartOf[i] < 0 || chartOf[j] < 0 || chartOf[i] == chartOf[j]) continue;
      const int va = m.F[i][k], vb = m.F[i][(k + 1) % 3];
      int ka = -1, kb = -1;
      for (int q = 0; q < 3; q++) { if (m.F[j][q] == va) ka = q; if (m.F[j][q] == vb) kb = q; }
      if (ka < 0 || kb < 0) continue;
      const Vec3f z = Vec3f::Zero();
      seams.push_back({nodeOf[3 * i + k], nodeOf[3 * i + (k + 1) % 3], nodeOf[3 * j + ka], nodeOf[3 * j + kb], z, z, z, z});
    }

  // ---- 5. Bilder einzeln laden, Ausschnitte in den Atlas übertragen ------------------------
  auto tex = std::make_shared<ImageU8>(W, H, 3);
  std::vector<uint8_t> viewOk(nView, 0);
  std::vector<std::vector<int>> chartsOfView(nView);
  for (int c = 0; c < nc; c++) chartsOfView[ch[c].view].push_back(c);
  int used = 0;
  for (auto& c : chartsOfView) used += !c.empty();
  int done = 0;
  for (int v = 0; v < nView; v++) {
    if (chartsOfView[v].empty()) continue;
    report(p, 0.45f + 0.35f * done++ / used, "Bilder werden übertragen");
    ImageU8 im = loadRgb(v);
    if (im.empty() || im.w < 2 || im.h < 2) { LOGW("texture", "Bild %d konnte nicht geladen werden", v); continue; }
    if (im.ch != 3) {
      ImageU8 c3(im.w, im.h, 3);
      for (size_t i = 0; i < (size_t)im.w * im.h; i++) for (int k = 0; k < 3; k++) c3.px[3 * i + k] = im.px[i * im.ch + (im.ch >= 3 ? k : 0)];
      im = std::move(c3);
    }
    viewOk[v] = 1;
    const TextureViewInfo& vi = views[v];
    // Bildpixel(aktuelle Stufe) = (x + 0.5) * s - 0.5
    while ((float)im.w / vi.w > 2.f * g && im.w > 8 && im.h > 8) im = halve(im);
    const float sx = (float)im.w / vi.w, sy = (float)im.h / vi.h;
    auto samp = [&](float x, float y) { return bilinear(im, (x + 0.5f) * sx - 0.5f, (y + 0.5f) * sy - 0.5f); };
    parallelFor(chartsOfView[v].size(), 1, [&](size_t qi) {
      const Chart& c = ch[chartsOfView[v][qi]];
      for (int y = 0; y < c.h; y++) {
        uint8_t* d = tex->row(c.oy + y) + 3 * c.ox;
        const float iy = c.y0 + (y - PAD) / g;
        for (int x = 0; x < c.w; x++) {
          const Vec3f s = samp(c.x0 + (x - PAD) / g, iy);
          for (int k = 0; k < 3; k++) d[3 * x + k] = u8(s[k]);
        }
      }
    });
    parallelFor(nn, 1024, [&](size_t i) {
      if (ch[nodeC[i]].view != v) return;
      const Vec3f t = project(vi, m.V[nodeV[i]]);
      nodeCol[i] = samp(t.x(), t.y());
    });
    if (o.colorCorrection)
      parallelFor(seams.size(), 256, [&](size_t i) {
        Seam& s = seams[i];
        for (int side = 0; side < 2; side++) {
          const int na = side ? s.na2 : s.na1, nb = side ? s.nb2 : s.nb1;
          if (ch[nodeC[na]].view != v) continue;
          const Vec3f a = project(vi, m.V[nodeV[na]]), b = project(vi, m.V[nodeV[nb]]);
          Vec3f sa = Vec3f::Zero(), sb = Vec3f::Zero();
          float wa = 0, wb = 0;
          for (int q = 0; q < 6; q++) {
            const float t = (q + 0.5f) / 6;
            const Vec3f col = samp(a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y()));
            const float w1 = (1 - t) * (1 - t), w2 = t * t;
            sa += w1 * col; wa += w1;
            sb += w2 * col; wb += w2;
          }
          (side ? s.a2 : s.a1) = sa / wa;
          (side ? s.b2 : s.b1) = sb / wb;
        }
      });
  }

  // ---- 6. Nahtausgleich: Korrektur je Knoten, glatt innerhalb der Karte -------------------
  report(p, 0.8f, "Nähte werden ausgeglichen");
  auto nodeOk = [&](int n) { return viewOk[ch[nodeC[n]].view] != 0; };
  if (o.colorCorrection && !seams.empty()) {
    struct Lk { int a, b; float w; Vec3f d; };  // w * (x_a - x_b - d)²
    std::vector<Lk> lk;
    lk.reserve(3 * (size_t)nf / 2 + 2 * seams.size());
    for (int i = 0; i < nf; i++) {
      if (chartOf[i] < 0) continue;
      for (int k = 0; k < 3; k++) {
        const int j = adj[3 * i + k];
        if (j >= 0 && j < i && chartOf[j] == chartOf[i]) continue;
        lk.push_back({nodeOf[3 * i + k], nodeOf[3 * i + (k + 1) % 3], 0.1f, Vec3f(Vec3f::Zero())});
      }
    }
    for (auto& s : seams) {
      if (!nodeOk(s.na1) || !nodeOk(s.na2)) continue;
      lk.push_back({s.na1, s.na2, 1.f, s.a2 - s.a1});
      lk.push_back({s.nb1, s.nb2, 1.f, s.b2 - s.b1});
    }
    std::vector<uint32_t> st(nn + 1, 0);
    for (auto& l : lk) { st[l.a + 1]++; st[l.b + 1]++; }
    for (int i = 0; i < nn; i++) st[i + 1] += st[i];
    std::vector<std::pair<int, float>> nbr(st[nn]);
    std::vector<float> diag(nn, 1e-3f);
    std::vector<Vec3f> r(nn, Vec3f(Vec3f::Zero())), z(nn), d(nn), Ad(nn);
    {
      std::vector<uint32_t> pos(st.begin(), st.end() - 1);
      for (auto& l : lk) {
        nbr[pos[l.a]++] = {l.b, l.w};
        nbr[pos[l.b]++] = {l.a, l.w};
        diag[l.a] += l.w; diag[l.b] += l.w;
        r[l.a] += l.w * l.d; r[l.b] -= l.w * l.d;
      }
    }
    auto dot = [&](const std::vector<Vec3f>& a, const std::vector<Vec3f>& b) {
      Vec3d s = Vec3d::Zero();
      for (int i = 0; i < nn; i++) s += a[i].cwiseProduct(b[i]).cast<double>();
      return s;
    };
    for (int i = 0; i < nn; i++) z[i] = r[i] / diag[i];
    d = z;
    Vec3d rz = dot(r, z);
    const Vec3d stop = rz * 1e-7;
    for (int it = 0; it < 250; it++) {
      if ((rz.array() <= stop.array() + 1e-12).all()) break;
      parallelFor(nn, 2048, [&](size_t i) {
        Vec3f s = diag[i] * d[i];
        for (uint32_t q = st[i]; q < st[i + 1]; q++) s -= nbr[q].second * d[nbr[q].first];
        Ad[i] = s;
      });
      const Vec3d dAd = dot(d, Ad);
      Vec3f al;
      for (int k = 0; k < 3; k++) al[k] = dAd[k] > 1e-20 ? (float)(rz[k] / dAd[k]) : 0.f;
      for (int i = 0; i < nn; i++) { corr[i] += al.cwiseProduct(d[i]); r[i] -= al.cwiseProduct(Ad[i]); z[i] = r[i] / diag[i]; }
      const Vec3d rz2 = dot(r, z);
      Vec3f be;
      for (int k = 0; k < 3; k++) be[k] = rz[k] > 1e-20 ? (float)(rz2[k] / rz[k]) : 0.f;
      for (int i = 0; i < nn; i++) d[i] = z[i] + be.cwiseProduct(d[i]);
      rz = rz2;
    }
    for (auto& c : corr) c = c.cwiseMax(-90.f).cwiseMin(90.f);
  }

  // ---- 7. Farben nicht gesehener Bereiche: weich aus der Umgebung + Eckpunktfarben ---------
  std::vector<Vec3f> fill(nv, Vec3f(Vec3f::Zero()));
  {
    const bool hasC = m.C.size() == m.V.size();
    std::vector<float> w(nv, 0);
    Vec3d mean = Vec3d::Zero();
    double mw = 0;
    for (int i = 0; i < nn; i++) {
      if (!nodeOk(i)) continue;
      fill[nodeV[i]] += nodeCol[i] + corr[i];
      w[nodeV[i]] += 1;
      mean += (nodeCol[i] + corr[i]).cast<double>();
      mw += 1;
    }
    const Vec3f avg = mw > 0 ? Vec3f((mean / mw).cast<float>()) : Vec3f(180, 180, 180);
    auto base = [&](int v) { return hasC ? Vec3f(m.C[v][0], m.C[v][1], m.C[v][2]) : avg; };
    std::vector<uint8_t> state(nv, 0);  // 1 = bekannt, 2 = erreicht
    std::vector<int> q;
    for (int v = 0; v < nv; v++) if (w[v] > 0) { fill[v] = fill[v] / w[v] - base(v); state[v] = 1; }
    bool need = !unseen.empty();
    for (int v : viewOk) need |= !v;
    if (need) {
      // Abweichung zur Grundfarbe schichtweise nach außen tragen, danach glätten
      for (int v = 0; v < nv; v++) if (state[v] == 1) q.push_back(v);
      const size_t known = q.size();
      for (size_t h = 0; h < q.size(); h++) {
        const int v = q[h];
        for (uint32_t c = vs[v]; c < vs[v + 1]; c++) {
          const Vec3i& f = m.F[vc[c] / 3];
          for (int k = 0; k < 3; k++) if (!state[f[k]]) { state[f[k]] = 2; fill[f[k]] = fill[v]; q.push_back(f[k]); }
        }
      }
      std::vector<Vec3f> t(nv);
      for (int it = 0; it < 60; it++) {
        parallelFor(q.size() - known, 512, [&](size_t i) {
          const int v = q[known + i];
          Vec3f s = Vec3f::Zero();
          int c = 0;
          for (uint32_t e = vs[v]; e < vs[v + 1]; e++) {
            const Vec3i& f = m.F[vc[e] / 3];
            for (int k = 0; k < 3; k++) if (f[k] != v) { s += fill[f[k]]; c++; }
          }
          t[v] = c ? Vec3f(s / c) : fill[v];
        });
        for (size_t i = known; i < q.size(); i++) fill[q[i]] = t[q[i]];
      }
    }
    for (int v = 0; v < nv; v++) fill[v] = (fill[v] + base(v)).cwiseMax(0.f).cwiseMin(255.f);
  }

  // ---- 8. Korrektur auf die Atlaspixel anwenden, UV setzen ---------------------------------
  report(p, 0.86f, "Textur wird geschrieben");
  std::vector<uint8_t> mask((size_t)W * H, 0);
  m.UV.assign(3 * (size_t)nf, Vec2f(Vec2f::Zero()));
  auto uvOf = [&](float x, float y) { return Vec2f((x + 0.5f) / W, 1.f - (y + 0.5f) / H); };
  parallelFor(nc, 1, [&](size_t ci) {
    const Chart& c = ch[ci];
    const TextureViewInfo& vi = views[c.view];
    const bool ok = viewOk[c.view];
    const int bx0 = c.ox, bx1 = c.ox + c.w - 1, by0 = c.oy, by1 = c.oy + c.h - 1;
    // jedes Pixel wird genau einmal korrigiert (mask), daher genügt ein Durchlauf direkt im Atlas
    for (int pass = 0; pass < 2; pass++) {
      const float margin = pass ? 0.8f : 0.f;  // 2. Durchgang: schmaler Saum außerhalb für bilineares Abtasten
      for (int q = c.f0; q < c.f1; q++) {
        const int f = order[q];
        float x[3], y[3];
        Vec3f k3[3];
        for (int k = 0; k < 3; k++) {
          const Vec3f t = project(vi, m.V[m.F[f][k]]);
          x[k] = c.ox + PAD + (t.x() - c.x0) * g;
          y[k] = c.oy + PAD + (t.y() - c.y0) * g;
          if (!pass) m.UV[3 * (size_t)f + k] = uvOf(x[k], y[k]);
          k3[k] = ok ? corr[nodeOf[3 * f + k]] : fill[m.F[f][k]];
        }
        const float det = (x[1] - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (y[1] - y[0]);
        if (std::fabs(det) < 1e-8f) continue;
        const float id = 1.f / det;
        // Pixelabstand zu den Kanten = Baryzentrische Koordinate × Höhe
        const float h0 = std::fabs(det) / std::max(1e-6f, std::hypot(x[2] - x[1], y[2] - y[1]));
        const float h1 = std::fabs(det) / std::max(1e-6f, std::hypot(x[2] - x[0], y[2] - y[0]));
        const float h2 = std::fabs(det) / std::max(1e-6f, std::hypot(x[1] - x[0], y[1] - y[0]));
        const int X0 = std::max(bx0, (int)std::ceil(std::min({x[0], x[1], x[2]}) - margin - 1e-3f)), X1 = std::min(bx1, (int)std::floor(std::max({x[0], x[1], x[2]}) + margin + 1e-3f));
        const int Y0 = std::max(by0, (int)std::ceil(std::min({y[0], y[1], y[2]}) - margin - 1e-3f)), Y1 = std::min(by1, (int)std::floor(std::max({y[0], y[1], y[2]}) + margin + 1e-3f));
        const float e = -margin - 1e-3f;
        for (int yy = Y0; yy <= Y1; yy++) {
          uint8_t* mk = &mask[(size_t)yy * W];
          uint8_t* d = tex->row(yy);
          for (int xx = X0; xx <= X1; xx++) {
            if (mk[xx]) continue;
            float b1 = ((xx - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (yy - y[0])) * id;
            float b2 = ((x[1] - x[0]) * (yy - y[0]) - (xx - x[0]) * (y[1] - y[0])) * id;
            float b0 = 1 - b1 - b2;
            if (b0 * h0 < e || b1 * h1 < e || b2 * h2 < e) continue;
            if (pass) {
              b0 = std::max(0.f, b0); b1 = std::max(0.f, b1); b2 = std::max(0.f, b2);
              const float s = 1.f / (b0 + b1 + b2);
              b0 *= s; b1 *= s; b2 *= s;
            }
            const Vec3f v = b0 * k3[0] + b1 * k3[1] + b2 * k3[2];
            for (int k = 0; k < 3; k++) d[3 * xx + k] = u8(ok ? d[3 * xx + k] + v[k] : v[k]);
            mk[xx] = 1;
          }
        }
      }
    }
  });
  const int perRow = std::max(1, W / cell);
  parallelFor(unseen.size(), 512, [&](size_t i) {
    const int f = unseen[i];
    const int x0 = (int)(i % perRow) * cell, y0 = cellY + (int)(i / perRow) * cell;
    const float in = cell == 6 ? 1.f : 0.f, len = cell == 6 ? 3.f : 2.f;
    const Vec3f a = fill[m.F[f][0]], b = fill[m.F[f][1]], c = fill[m.F[f][2]];
    m.UV[3 * (size_t)f] = uvOf(x0 + in, y0 + in);
    m.UV[3 * (size_t)f + 1] = uvOf(x0 + in + len, y0 + in);
    m.UV[3 * (size_t)f + 2] = uvOf(x0 + in, y0 + in + len);
    for (int y = 0; y < cell; y++)
      for (int x = 0; x < cell; x++) {
        const Vec3f v = a + (b - a) * ((x - in) / len) + (c - a) * ((y - in) / len);
        uint8_t* d = tex->row(y0 + y) + 3 * (x0 + x);
        for (int k = 0; k < 3; k++) d[k] = u8(v[k]);
        mask[(size_t)(y0 + y) * W + x0 + x] = 1;
      }
  });

  // ---- 9. Ränder aufdicken und Leerflächen füllen ------------------------------------------
  report(p, 0.93f, "Textur wird geschrieben");
  for (int it = 0; it < PAD; it++) {
    std::vector<uint8_t> next = mask;
    parallelFor(H, 16, [&](size_t yy) {
      const int y = (int)yy;
      for (int x = 0; x < W; x++) {
        if (mask[(size_t)y * W + x]) continue;
        int s[3] = {0, 0, 0}, c = 0;
        for (int y1 = std::max(0, y - 1); y1 <= std::min(H - 1, y + 1); y1++)
          for (int x1 = std::max(0, x - 1); x1 <= std::min(W - 1, x + 1); x1++) {
            if (!mask[(size_t)y1 * W + x1]) continue;
            const uint8_t* q = tex->row(y1) + 3 * x1;
            s[0] += q[0]; s[1] += q[1]; s[2] += q[2]; c++;
          }
        if (!c) continue;
        uint8_t* d = tex->row(y) + 3 * x;
        for (int k = 0; k < 3; k++) d[k] = (uint8_t)((s[k] + c / 2) / c);
        next[(size_t)y * W + x] = 1;
      }
    });
    mask.swap(next);
  }
  pushPull(*tex, mask);
  m.texture = tex;
  LOGI("texture", "%d Dreiecke, %d Ansichten (%d benutzt), %d Karten, %zu ohne Bild, Atlas %dx%d, Maßstab %.2f", nf, nView, used, nc, unseen.size(), W, H, g);
  report(p, 1, "Textur fertig");
}
}  // namespace scany
