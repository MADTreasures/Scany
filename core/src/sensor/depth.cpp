#include "sensor/depth.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "base/parallel.h"

namespace scany {

void unpackY10(const uint8_t* src, int w, int h, ImageU16& out, bool flip) {
  if (out.w != w || out.h != h) out = ImageU16(w, h);
  parallelFor(h, 32, [&](size_t y) {
    const uint8_t* g = src + y * (w * 10 / 8);
    uint16_t* o = out.row((int)y);
    for (int x = 0; x + 3 < w; x += 4, g += 5) {
      uint16_t v[4] = {(uint16_t)(g[0] << 2 | g[1] >> 6), (uint16_t)((g[1] & 0x3F) << 4 | g[2] >> 4), (uint16_t)((g[2] & 0x0F) << 6 | g[3] >> 2), (uint16_t)((g[3] & 3) << 8 | g[4])};
      if (flip) for (int k = 0; k < 4; k++) o[w - 1 - x - k] = v[k];
      else for (int k = 0; k < 4; k++) o[x + k] = v[k];
    }
  });
}
void unpackY14(const uint8_t* src, int w, int h, ImageU16& out, bool flip) {
  if (out.w != w || out.h != h) out = ImageU16(w, h);
  parallelFor(h, 32, [&](size_t y) {
    const uint8_t* g = src + y * (w * 14 / 8);
    uint16_t* o = out.row((int)y);
    for (int x = 0; x + 3 < w; x += 4, g += 7) {
      uint16_t v[4] = {(uint16_t)(g[0] << 6 | g[1] >> 2), (uint16_t)((g[1] & 3) << 12 | g[2] << 4 | g[3] >> 4), (uint16_t)((g[3] & 0x0F) << 10 | g[4] << 2 | g[5] >> 6),
                       (uint16_t)((g[5] & 0x3F) << 8 | g[6])};
      if (flip) for (int k = 0; k < 4; k++) o[w - 1 - x - k] = v[k];
      else for (int k = 0; k < 4; k++) o[x + k] = v[k];
    }
  });
}

int clearGarbledRows(ImageU16& raw, bool y14) {
  std::vector<uint8_t> bad(raw.h, 0);
  parallelFor(raw.h > 0 ? raw.h - 1 : 0, 32, [&](size_t yy) {
    int y = (int)yy + 1, ok = 0, hits = 0;
    const uint16_t *a = raw.row(y - 1), *b = raw.row(y);
    for (int x = 0; x < raw.w; x += 4) {
      int p = a[x], q = b[x];
      if (!p || !q || (y14 && (p % 64 == 0 || q % 64 == 0))) continue;
      ok++;
      int d = q - p;
      if (d && d % 64 == 0) hits++;
    }
    bad[y] = hits >= 10 && hits >= 0.15f * ok;
  });
  std::vector<uint8_t> clr(raw.h, 0);
  int n = 0;
  for (int y = 0; y < raw.h; y++) if (bad[y]) for (int k = std::max(0, y - 8); k <= std::min(raw.h - 1, y + 8); k++) clr[k] = 1;
  for (int y = 0; y < raw.h; y++) if (clr[y]) { memset(raw.row(y), 0, raw.w * 2); n++; }
  return n;
}
int decodeChipDepth(const usb::Frame& f, ImageU16& raw, bool flip) {
  bool y14 = f.fmt == usb::Fmt::Y14;
  if (y14) unpackY14(f.data.data(), f.w, f.h, raw, flip);
  else if (f.fmt == usb::Fmt::Y10) unpackY10(f.data.data(), f.w, f.h, raw, flip);
  else if (f.fmt == usb::Fmt::Y16) {
    if (raw.w != f.w || raw.h != f.h) raw = ImageU16(f.w, f.h);
    for (int y = 0; y < f.h; y++) { auto* s = (const uint16_t*)(f.data.data() + (size_t)y * f.w * 2); for (int x = 0; x < f.w; x++) raw.at(flip ? f.w - 1 - x : x, y) = s[x]; }
  } else throw Error("Unbekanntes Tiefenformat");
  int n = clearGarbledRows(raw, y14);
  if (y14) for (auto& v : raw.px) if (v < 16) v = 0;
  return n;
}
void flipGrey(const uint8_t* src, int w, int h, ImageU8& out, bool flip) {
  if (out.w != w || out.h != h || out.ch != 1) out = ImageU8(w, h);
  if (!flip) { memcpy(out.px.data(), src, (size_t)w * h); return; }
  parallelFor(h, 32, [&](size_t y) { const uint8_t* s = src + y * w; uint8_t* o = out.row((int)y); for (int x = 0; x < w; x++) o[x] = s[w - 1 - x]; });
}

void flipGreyShift(const uint8_t* src, int w, int h, ImageU8& out, bool flip, int dy) {
  if (dy == 0) return flipGrey(src, w, h, out, flip);
  if (out.w != w || out.h != h || out.ch != 1) out = ImageU8(w, h);
  parallelFor(h, 32, [&](size_t y) {
    uint8_t* o = out.row((int)y);
    int sy = (int)y + dy;
    if (sy < 0 || sy >= h) { memset(o, 0, w); return; }
    const uint8_t* s = src + (size_t)sy * w;
    if (flip) for (int x = 0; x < w; x++) o[x] = s[w - 1 - x]; else memcpy(o, s, w);
  });
}

void flipGreyShiftF(const uint8_t* src, int w, int h, ImageU8& out, bool flip, float dy) {
  const int d0 = (int)std::floor(dy); const int t = (int)std::lround((dy - d0) * 256);
  if (t == 0) return flipGreyShift(src, w, h, out, flip, d0);
  if (t == 256) return flipGreyShift(src, w, h, out, flip, d0 + 1);
  if (out.w != w || out.h != h || out.ch != 1) out = ImageU8(w, h);
  parallelFor(h, 32, [&](size_t y) {
    uint8_t* o = out.row((int)y);
    const int s0 = (int)y + d0, s1 = s0 + 1;
    if (s0 < 0 || s1 >= h) { memset(o, 0, w); return; }
    const uint8_t *p = src + (size_t)s0 * w, *q = src + (size_t)s1 * w;
    if (flip) for (int x = 0; x < w; x++) { const int k = w - 1 - x; o[x] = (uint8_t)((p[k] * (256 - t) + q[k] * t + 128) >> 8); }
    else for (int x = 0; x < w; x++) o[x] = (uint8_t)((p[x] * (256 - t) + q[x] * t + 128) >> 8);
  });
}

void filterDepth(ImageU16& raw, const DepthLaw& law, const RigModel& m, const DepthFilter& f) {
  const int w = raw.w, h = raw.h;
  // zulässiger Rohwertbereich
  float rNear = law.a / f.zMin - law.b, rFar = law.a / f.zMax - law.b;
  int lo = std::clamp((int)std::floor(std::min(rNear, rFar)), 1, 65535), hi = std::clamp((int)std::ceil(std::max(rNear, rFar)), 1, 65535);
  static thread_local ImageU16 tmpBuf;
  ImageU16& tmp = tmpBuf;      // Referenz: thread_local-Namen würden in den Arbeitsthreads auf deren eigene Kopie zeigen
  tmp = raw;
  // Nachbar gehört zur selben Fläche, wenn der Rohwert (linear in 1/z) höchstens um 'tol' abweicht. 1.2 mm bei typischem Abstand,
  // mit z² skaliert über die Umrechnung in Rohwerte.
  parallelFor(h, 16, [&](size_t yy) {
    int y = (int)yy;
    uint16_t* o = raw.row(y);
    if (y == 0 || y == h - 1) { memset(o, 0, w * 2); return; }
    const uint16_t *a = tmp.row(y - 1), *b = tmp.row(y), *c = tmp.row(y + 1);
    o[0] = o[w - 1] = 0;
    for (int x = 1; x < w - 1; x++) {
      int v = b[x];
      if (v < lo || v > hi) { o[x] = 0; continue; }
      // Tiefensprung, der einer Flächenneigung von ~80° entspricht: dz = z/f * tan(80°) -> in Rohwerten
      float z = law.a / (v + law.b), dz = z / m.fx * 6.f + 0.15f;
      int tol = std::max(1, (int)(dz * (v + law.b) * (v + law.b) / law.a));
      int n = 0;
      auto near = [&](int q) { return q && std::abs(q - v) <= tol; };
      n += near(a[x - 1]); n += near(a[x]); n += near(a[x + 1]); n += near(b[x - 1]); n += near(b[x + 1]); n += near(c[x - 1]); n += near(c[x]); n += near(c[x + 1]);
      if (n < f.minNeighbors) o[x] = 0;
    }
  });
  if (f.speckle <= 0) return;
  // kleine Flecken: Zusammenhang auf einem Viertelraster ist schnell und genügt für Störinseln
  const int s = 2, sw = w / s, sh = h / s;
  static thread_local std::vector<int> parentBuf, sizeBuf;
  auto &parent = parentBuf, &size = sizeBuf;
  parent.assign((size_t)sw * sh, -1);
  size.assign(parent.size(), 0);
  auto find = [&](int i) { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
  auto val = [&](int x, int y) { return (int)raw.at(x * s, y * s); };
  for (int y = 0; y < sh; y++)
    for (int x = 0; x < sw; x++) {
      int v = val(x, y);
      if (!v) continue;
      int i = y * sw + x;
      parent[i] = i;
      float z = law.a / (v + law.b);
      int tol = std::max(1, (int)((z / m.fx * 6.f * s + 0.2f) * (v + law.b) * (v + law.b) / law.a));
      if (x && parent[i - 1] >= 0 && std::abs(val(x - 1, y) - v) <= tol) parent[find(i)] = find(i - 1);
      if (y && parent[i - sw] >= 0 && std::abs(val(x, y - 1) - v) <= tol) parent[find(i)] = find(i - sw);
    }
  for (size_t i = 0; i < parent.size(); i++) if (parent[i] >= 0) size[find((int)i)]++;
  int minSize = std::max(1, f.speckle / (s * s));
  parallelFor(sh, 32, [&](size_t yy) {
    int y = (int)yy;
    for (int x = 0; x < sw; x++) {
      int i = y * sw + x, r = i;
      bool kill = parent[i] < 0;
      if (!kill) { while (parent[r] != r) r = parent[r]; kill = size[r] < minSize; }
      if (kill) for (int dy = 0; dy < s; dy++) for (int dx = 0; dx < s; dx++) {
        // Bei ungültigem Rasterpunkt die Nachbarpixel behalten, wenn ein anderer Rasterpunkt sie trägt
        if (parent[i] < 0 && (dx || dy)) {
          int nx = std::min(sw - 1, x + dx), ny = std::min(sh - 1, y + dy), j = ny * sw + nx;
          if (parent[j] >= 0) { int q = j; while (parent[q] != q) q = parent[q]; if (size[q] >= minSize) continue; }
        }
        raw.at(x * s + dx, y * s + dy) = 0;
      }
    }
  });
}

void downsampleDepth(const ImageU16& raw, const DepthLaw& law, int k, ImageF& out) {
  int w = raw.w / k, h = raw.h / k;
  if (out.w != w || out.h != h) out = ImageF(w, h);
  parallelFor(h, 8, [&](size_t yy) {
    float* o = out.row((int)yy);
    uint16_t v[64];
    int st = k > 8 ? k / 8 : 1;
    for (int x = 0; x < w; x++) {
      int n = 0, tot = 0;
      for (int dy = 0; dy < k; dy += st) { const uint16_t* r = raw.row((int)yy * k + dy) + x * k; for (int dx = 0; dx < k; dx += st) { tot++; if (r[dx]) v[n++] = r[dx]; } }
      if (n * 3 < tot || !n) { o[x] = 0; continue; }
      std::nth_element(v, v + n / 2, v + n);
      int med = v[n / 2], tol = std::max(2, (int)(0.012f * (med + law.b)));  // ~1.2 % der Entfernung
      long s = 0; int c = 0;
      for (int i = 0; i < n; i++) if (std::abs(v[i] - med) <= tol) { s += v[i]; c++; }
      o[x] = c * 4 >= tot ? law.a / ((float)s / c + law.b) : 0;
    }
  });
}
void halveDepth(const ImageF& in, ImageF& out) {
  int w = in.w / 2, h = in.h / 2;
  if (out.w != w || out.h != h) out = ImageF(w, h);
  parallelFor(h, 16, [&](size_t yy) {
    const float *a = in.row((int)yy * 2), *b = a + in.w;
    float* o = out.row((int)yy);
    for (int x = 0; x < w; x++) {
      float v[4] = {a[2 * x], a[2 * x + 1], b[2 * x], b[2 * x + 1]}, mx = std::max(std::max(v[0], v[1]), std::max(v[2], v[3]));
      float s = 0; int n = 0;
      for (float q : v) if (q > 0 && mx - q < 0.02f * mx) { s += q; n++; }
      o[x] = n >= 2 ? s / n : 0;
    }
  });
}
void smoothDepth(const ImageF& in, ImageF& out) {
  if (out.w != in.w || out.h != in.h) out = ImageF(in.w, in.h);
  parallelFor(in.h, 16, [&](size_t yy) {
    int y = (int)yy;
    float* o = out.row(y);
    for (int x = 0; x < in.w; x++) {
      float c = in.at(x, y);
      if (c <= 0 || y < 1 || x < 1 || y >= in.h - 1 || x >= in.w - 1) { o[x] = c; continue; }
      float tol = 0.006f * c + 0.3f, s = 0, ws = 0;
      for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
        float q = in.at(x + dx, y + dy);
        if (q > 0 && std::fabs(q - c) < tol) { float wgt = (dx ? 1.f : 2.f) * (dy ? 1.f : 2.f); s += wgt * q; ws += wgt; }
      }
      o[x] = s / ws;
    }
  });
}
void depthNormals(const ImageF& z, const RigModel& m, Image<Vec3f>& n) {
  if (n.w != z.w || n.h != z.h) n = Image<Vec3f>(z.w, z.h, 1, Vec3f(0, 0, 0));
  parallelFor(z.h, 16, [&](size_t yy) {
    int y = (int)yy;
    Vec3f* o = n.row(y);
    for (int x = 0; x < z.w; x++) {
      o[x].setZero();
      if (x < 1 || y < 1 || x >= z.w - 1 || y >= z.h - 1) continue;
      float c = z.at(x, y);
      if (c <= 0) continue;
      float l = z.at(x - 1, y), r = z.at(x + 1, y), u = z.at(x, y - 1), d = z.at(x, y + 1), tol = 0.03f * c + 1.f;
      auto ok = [&](float q) { return q > 0 && std::fabs(q - c) < tol; };
      Vec3f pc = m.backproject(x, y, c), dx, dy;
      if (ok(l) && ok(r)) dx = m.backproject(x + 1, y, r) - m.backproject(x - 1, y, l);
      else if (ok(r)) dx = m.backproject(x + 1, y, r) - pc; else if (ok(l)) dx = pc - m.backproject(x - 1, y, l); else continue;
      if (ok(u) && ok(d)) dy = m.backproject(x, y + 1, d) - m.backproject(x, y - 1, u);
      else if (ok(d)) dy = m.backproject(x, y + 1, d) - pc; else if (ok(u)) dy = pc - m.backproject(x, y - 1, u); else continue;
      Vec3f q = dy.cross(dx);
      float len = q.norm();
      if (len < 1e-9f) continue;
      q /= len;
      if (q.dot(pc) > 0) q = -q;
      // sehr flach gesehene Flächen sind unzuverlässig
      if (-q.dot(pc) < 0.12f * pc.norm()) continue;
      o[x] = q;
    }
  });
}
}  // namespace scany
