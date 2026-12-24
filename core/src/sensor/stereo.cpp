#include "sensor/stereo.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>

#include "base/parallel.h"

namespace scany {
namespace {
constexpr int R = 3, N = (2 * R + 1) * (2 * R + 1);  // 7x7 auf halber Auflösung (= 14x14 im Vollbild)

void half(const ImageU8& in, ImageU8& out) {
  int w = in.w / 2, h = in.h / 2;
  if (out.w != w || out.h != h) out = ImageU8(w, h);
  parallelFor(h, 32, [&](size_t y) {
    const uint8_t *a = in.row((int)y * 2), *b = a + in.w;
    uint8_t* o = out.row((int)y);
    for (int x = 0; x < w; x++) o[x] = (uint8_t)((a[2 * x] + a[2 * x + 1] + b[2 * x] + b[2 * x + 1] + 2) >> 2);
  });
}
/// Fenstersumme und 1/sqrt(N*Σx² - (Σx)²)
void stats(const ImageU8& im, Image<int32_t>& sum, ImageF& inv) {
  int w = im.w, h = im.h;
  if (sum.w != w || sum.h != h) { sum = Image<int32_t>(w, h); inv = ImageF(w, h); }
  parallelRange(h, 32, [&](size_t y0, size_t y1) {
    std::vector<int32_t> c1(w, 0), c2(w, 0);
    for (int y = (int)y0; y < (int)y1; y++) {
      std::fill(c1.begin(), c1.end(), 0); std::fill(c2.begin(), c2.end(), 0);
      if (y < R || y >= h - R) { memset(sum.row(y), 0, w * 4); memset(inv.row(y), 0, w * 4); continue; }
      for (int k = -R; k <= R; k++) { const uint8_t* r = im.row(y + k); for (int x = 0; x < w; x++) { c1[x] += r[x]; c2[x] += r[x] * r[x]; } }
      int32_t* s = sum.row(y); float* v = inv.row(y);
      for (int x = 0; x < w; x++) { s[x] = 0; v[x] = 0; }
      for (int x = R; x < w - R; x++) {
        int32_t a = 0, b = 0;
        for (int k = -R; k <= R; k++) { a += c1[x + k]; b += c2[x + k]; }
        s[x] = a;
        float var = (float)N * b - (float)a * a;
        v[x] = var > N * N * 2.5f ? 1.f / std::sqrt(var) : 0;   // Kontrast < ~1.6 Graustufen: nichts zu messen
      }
    }
  });
}
constexpr int kBand = 25, kNone = -100000;
}  // namespace

RigModel strided(const RigModel& m, int k) {
  RigModel r = m;
  r.w = m.w / k; r.h = m.h / k; r.fx = m.fx / k; r.fy = m.fy / k; r.cx = m.cx / k; r.cy = m.cy / k;
  return r;
}

namespace {
/// Mittel über k x k Pixel
void shrink(const ImageU8& in, int k, ImageU8& out) {
  int w = in.w / k, h = in.h / k;
  out = ImageU8(w, h);
  parallelFor(h, 16, [&](size_t y) {
    uint8_t* o = out.row((int)y);
    for (int x = 0; x < w; x++) {
      int s = 0;
      for (int j = 0; j < k; j++) { const uint8_t* r = in.row((int)y * k + j) + x * k; for (int i = 0; i < k; i++) s += r[i]; }
      o[x] = (uint8_t)((s + k * k / 2) / (k * k));
    }
  });
}
struct Win { float mean, inv; };   // inv = 1/sqrt(Σ(x-mean)²), 0 bei zu wenig Kontrast
Win winStat(const ImageU8& im, int x, int y, int r, float minStd) {
  int s = 0, q = 0; const int n = (2 * r + 1) * (2 * r + 1);
  for (int j = -r; j <= r; j++) { const uint8_t* p = im.row(y + j) + x; for (int i = -r; i <= r; i++) { s += p[i]; q += p[i] * p[i]; } }
  float var = q - (float)s * s / n;
  return {(float)s / n, var > minStd * minStd * n ? 1.f / std::sqrt(var) : 0.f};
}
float zncc(const ImageU8& a, int ax, int ay, const Win& wa, const ImageU8& b, int bx, int by, int r, float minStd) {
  Win wb = winStat(b, bx, by, r, minStd);
  if (wb.inv == 0) return -1;
  int s = 0; const int n = (2 * r + 1) * (2 * r + 1);
  for (int j = -r; j <= r; j++) { const uint8_t *p = a.row(ay + j) + ax, *q = b.row(by + j) + bx; for (int i = -r; i <= r; i++) s += p[i] * q[i]; }
  return (s - n * wa.mean * wb.mean) * wa.inv * wb.inv;
}
}  // namespace

StereoProbe probeStereo(const ImageU8& ref, const ImageU8& other, const RigModel& m, float zMin, float zMax, bool mirrored, bool rows) {
  StereoProbe out;
  if (ref.w != other.w || ref.h != other.h || ref.w < 160 || !(m.baselineFocal > 0)) return out;
  const int k = std::max(1, ref.w / 320), R = 3;
  ImageU8 a, b;
  shrink(ref, k, a); shrink(other, k, b);
  const int w = a.w, h = a.h;
  // Disparität in verkleinerten Pixeln; z = unendlich entspricht -dispOffset
  const float bf = m.baselineFocal / k, off = m.dispOffset / k;
  const int dLo = (int)std::floor(-off) - 1, dHi = std::min((int)std::ceil(bf / (0.55f * zMin) - off) + 1, w);
  const int sgn = mirrored ? -1 : 1;     // gespiegelt: x(other) = x(ref) + D
  struct Hit { int x, y, d; float sub; };
  const int step = 3, rowsN = (h - 2 * R - 2) / step;
  std::vector<std::vector<Hit>> hits(std::max(0, rowsN));
  std::vector<int> cand(std::max(0, rowsN), 0);
  parallelFor(std::max(0, rowsN), 2, [&](size_t ri) {
    const int y = R + 1 + (int)ri * step;
    std::vector<float> sc(dHi - dLo + 1);
    for (int x = R + 1; x < w - R - 1; x += step) {
      Win wa = winStat(a, x, y, R, 5.f);
      if (wa.inv == 0) continue;
      cand[ri]++;
      float best = -1, second = -1; int bd = 0;
      for (int d = dLo; d <= dHi; d++) {
        int xo = x - sgn * d;
        float s = xo < R || xo >= w - R ? -1.f : zncc(a, x, y, wa, b, xo, y, R, 5.f);
        sc[d - dLo] = s;
        if (s > best) { best = s; bd = d; }
      }
      if (best < 0.8f) continue;
      for (int d = dLo; d <= dHi; d++) if (std::abs(d - bd) > 1 && sc[d - dLo] > second) second = sc[d - dLo];
      if (best - second < 0.12f) continue;
      float sub = 0;
      if (bd > dLo && bd < dHi) { float l = sc[bd - 1 - dLo], r = sc[bd + 1 - dLo], den = l - 2 * best + r; if (l > -1 && r > -1 && den < -1e-6f) sub = std::clamp(0.5f * (l - r) / den, -0.5f, 0.5f); }
      hits[ri].push_back({x, y, bd, sub});
    }
  });
  std::vector<Hit> all; std::vector<float> zs;
  for (size_t i = 0; i < hits.size(); i++) { out.candidates += cand[i]; all.insert(all.end(), hits[i].begin(), hits[i].end()); }
  out.matched = (int)all.size();
  if (out.candidates < 30) return out;
  out.coverage = (float)out.matched / out.candidates;
  int nIn = 0, nNear = 0, nFar = 0;
  for (auto& q : all) {
    float d = q.d + q.sub + off, z = d > 0.05f ? bf / d : 1e9f;
    if (q.d + q.sub > 1.15f * off + 1) out.decisive++;
    zs.push_back(z);
    (z < zMin ? nNear : z > zMax ? nFar : nIn)++;
  }
  if (!all.empty()) {
    out.inRange = (float)nIn / all.size(); out.tooNear = (float)nNear / all.size(); out.tooFar = (float)nFar / all.size();
    std::nth_element(zs.begin(), zs.begin() + zs.size() / 2, zs.end()); out.zMedian = zs[zs.size() / 2];
  }
  if (rows && all.size() >= 30) {
    // Zeilenversatz in voller Auflösung: um die grobe Zuordnung herum in x und y suchen
    const int Rf = 5, W = ref.w, H = ref.h;
    std::vector<float> dys(all.size(), NAN);
    parallelFor(all.size(), 16, [&](size_t i) {
      const Hit& q = all[i];
      int x = q.x * k + k / 2, y = q.y * k + k / 2, d = (int)std::lround((q.d + q.sub) * k);
      if (x < Rf + 1 || y < Rf + 4 || x >= W - Rf - 1 || y >= H - Rf - 4) return;
      Win wa = winStat(ref, x, y, Rf, 4.f);
      if (wa.inv == 0) return;
      float col[7]; float best = -1; int by = 0;
      for (int dy = -3; dy <= 3; dy++) {
        float bs = -1;
        for (int dx = -k - 1; dx <= k + 1; dx++) { int xo = x - sgn * d + dx; if (xo < Rf || xo >= W - Rf) continue; bs = std::max(bs, zncc(ref, x, y, wa, other, xo, y + dy, Rf, 4.f)); }
        col[dy + 3] = bs;
        if (bs > best) { best = bs; by = dy; }
      }
      if (best < 0.7f) return;
      float sub = 0;
      if (by > -3 && by < 3) { float l = col[by + 2], r = col[by + 4], den = l - 2 * best + r; if (l > -1 && r > -1 && den < -1e-6f) sub = std::clamp(0.5f * (l - r) / den, -0.5f, 0.5f); }
      else return;                                        // Maximum am Rand: unzuverlässig
      dys[i] = by + sub;
    });
    std::vector<float> v;
    for (float d : dys) if (!std::isnan(d)) v.push_back(d);
    out.rowSamples = (int)v.size();
    if (v.size() >= 20) {
      std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); out.rowOffset = v[v.size() / 2];
      for (auto& d : v) d = std::fabs(d - out.rowOffset);
      std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); out.rowSpread = v[v.size() / 2];
    }
  }
  return out;
}

namespace {
constexpr int kTile = 16;                 // Kachelbreite der Suchbereiche (halbe Pixel)
/// Erlaubte Verschiebungen je Zeilenband und Kachel als Bitfeld (Bit i = Verschiebung base + i). So bleiben auch bei mehreren
/// Tiefenschichten in einer Kachel nur die Umgebungen der grob gefundenen Werte zu durchsuchen.
struct TileMask {
  int base = 0, n = 0, words = 0, tpb = 0;
  std::vector<uint64_t> bits;
  void init(int bands, int tilesPerBand, int d0, int d1) { base = d0; n = d1 - d0 + 1; words = (n + 63) / 64; tpb = tilesPerBand; bits.assign((size_t)bands * tpb * words, 0); }
  uint64_t* tile(int band, int t) { return &bits[((size_t)band * tpb + t) * words]; }
  const uint64_t* tile(int band, int t) const { return &bits[((size_t)band * tpb + t) * words]; }
  void allow(int band, int t, int lo, int hi) { uint64_t* w = tile(band, t); for (int d = std::max(lo, base); d <= std::min(hi, base + n - 1); d++) w[(d - base) >> 6] |= 1ull << ((d - base) & 63); }
  bool has(const uint64_t* w, int d) const { const int i = d - base; return i >= 0 && i < n && (w[i >> 6] >> (i & 63) & 1); }
};
struct Level { const ImageU8 *a, *b; const Image<int32_t> *sa, *sb; const ImageF *ia, *ib; };

/// Beste Verschiebung je Pixel des Bezugsbildes (ZNCC über 7x7, gleitend berechnet) mit Eindeutigkeitsprüfung; für das andere
/// Bild wird dasselbe mitgeführt (Links/Rechts-Prüfung). tiles: je Zeilenband und Kachel die erlaubten Verschiebungen; nullptr =
/// überall [dLo, dHi]. Kacheln ohne Eintrag werden übersprungen.
void searchLevel(const Level& L, int dLo, int dHi, const TileMask* tiles, float minScore, float uniq, ImageF& best, ImageF& bestR,
                 Image<int32_t>& disp, Image<int32_t>& dispR) {
  const ImageU8 &A = *L.a, &B = *L.b;
  const int w = A.w, h = A.h;
  if (best.w != w || best.h != h) { best = ImageF(w, h); bestR = ImageF(w, h); disp = Image<int32_t>(w, h); dispR = Image<int32_t>(w, h); }
  const int bands = (h + kBand - 1) / kBand;
  parallelFor(bands, 1, [&](size_t bi) {
    const int y0 = (int)bi * kBand, y1 = std::min(h, y0 + kBand);
    for (int y = y0; y < y1; y++) {
      float *b1 = best.row(y), *b2 = bestR.row(y);
      int32_t *p1 = disp.row(y), *p2 = dispR.row(y);
      for (int x = 0; x < w; x++) { b1[x] = b2[x] = -1; p1[x] = p2[x] = kNone; }
    }
    int d0 = dLo, d1 = dHi;
    const int tpb = tiles ? tiles->tpb : 0;
    if (tiles) {
      // Vereinigung aller Kacheln des Bandes: kleinste und grösste erlaubte Verschiebung
      std::vector<uint64_t> any(tiles->words, 0);
      for (int t = 0; t < tpb; t++) { const uint64_t* w = tiles->tile((int)bi, t); for (int i = 0; i < tiles->words; i++) any[i] |= w[i]; }
      int lo = -1, hi = -1;
      for (int i = 0; i < tiles->n; i++) if (any[i >> 6] >> (i & 63) & 1) { if (lo < 0) lo = i; hi = i; }
      if (lo < 0) return;
      d0 = std::max(dLo, tiles->base + lo); d1 = std::min(dHi, tiles->base + hi);
    }
    if (d0 > d1) return;
    const int D = d1 - d0 + 1;
    // Je Verschiebung: Abschnitte, in denen bewertet wird (sv), und – um das Fenster erweitert – in denen Spaltensummen geführt werden (av)
    std::vector<int> sStart(D + 1, 0), aStart(D + 1, 0);
    std::vector<std::pair<int, int>> sv, av;
    for (int k = 0; k < D; k++) {
      const int d = d0 + k;
      sStart[k] = (int)sv.size(); aStart[k] = (int)av.size();
      const int vs = std::max(R, d + R), ve = std::min(w - R, w - R + d);
      if (vs >= ve) continue;
      if (!tiles) sv.push_back({vs, ve});
      else {
        int cs = -1, ce = -1;
        for (int t = 0; t < tpb; t++) {
          if (!tiles->has(tiles->tile((int)bi, t), d)) continue;
          const int xs = std::max(vs, t * kTile), xe = std::min(ve, (t + 1) * kTile);
          if (xs >= xe) continue;
          if (cs >= 0 && xs <= ce) ce = xe;
          else { if (cs >= 0) sv.push_back({cs, ce}); cs = xs; ce = xe; }
        }
        if (cs >= 0) sv.push_back({cs, ce});
      }
      for (int i = sStart[k]; i < (int)sv.size(); i++) {
        const int as = sv[i].first - R, ae = sv[i].second + R;
        if ((int)av.size() > aStart[k] && as <= av.back().second) av.back().second = ae; else av.push_back({as, ae});
      }
    }
    sStart[D] = (int)sv.size(); aStart[D] = (int)av.size();
    if (sv.empty()) return;
    std::vector<int32_t> col((size_t)D * w, 0);
    std::vector<float> sc(w), second(w);
    std::vector<int32_t> tmp(w);
    auto addRow = [&](int y, int sign) {
      const uint8_t *a = A.row(y), *b = B.row(y);
      for (int k = 0; k < D; k++) {
        const int d = d0 + k;
        int32_t* c = &col[(size_t)k * w];
        const uint8_t* bb = b - d;
        for (int i = aStart[k]; i < aStart[k + 1]; i++) {
          const int xs = av[i].first, xe = av[i].second;
          if (sign > 0) for (int x = xs; x < xe; x++) c[x] += a[x] * bb[x];
          else for (int x = xs; x < xe; x++) c[x] -= a[x] * bb[x];
        }
      }
    };
    const int ya = std::max(y0, R), yb = std::min(y1, h - R);
    if (ya >= yb) return;
    for (int k = -R; k < R; k++) addRow(ya + k, 1);
    for (int y = ya; y < yb; y++) {
      addRow(y + R, 1);
      float *b1 = best.row(y), *b2 = bestR.row(y);
      int32_t *p1 = disp.row(y), *p2 = dispR.row(y);
      const int32_t *s1 = L.sa->row(y), *s2 = L.sb->row(y);
      const float *v1 = L.ia->row(y), *v2 = L.ib->row(y);
      std::fill(second.begin(), second.end(), -1.f);
      for (int k = 0; k < D; k++) {
        const int d = d0 + k;
        const int32_t* c = &col[(size_t)k * w];
        const int32_t* s2d = s2 - d; const float* v2d = v2 - d;
        float* b2d = b2 - d; int32_t* p2d = p2 - d;
        const int32_t dd = d;
        for (int i = sStart[k]; i < sStart[k + 1]; i++) {
          const int xs = sv[i].first, xe = sv[i].second;
          for (int x = xs; x < xe; x++) tmp[x] = c[x - 3] + c[x - 2] + c[x - 1] + c[x] + c[x + 1] + c[x + 2] + c[x + 3];
          for (int x = xs; x < xe; x++) sc[x] = ((float)N * tmp[x] - (float)s1[x] * s2d[x]) * v1[x] * v2d[x];
          for (int x = xs; x < xe; x++) {
            float s = sc[x];
            bool g = s > b1[x];
            // zweitbester Wert zählt nur, wenn er nicht direkt neben dem besten liegt
            float oldB = b1[x]; int32_t oldD = p1[x];
            b1[x] = g ? s : oldB;
            p1[x] = g ? dd : oldD;
            float cand = g ? (dd - oldD > 2 ? oldB : -1.f) : (dd - oldD > 2 ? s : -1.f);
            second[x] = second[x] > cand ? second[x] : cand;
          }
          for (int x = xs; x < xe; x++) { float s = sc[x]; bool g = s > b2d[x]; b2d[x] = g ? s : b2d[x]; p2d[x] = g ? dd : p2d[x]; }
        }
      }
      // Eindeutigkeit + Mindestgüte
      for (int x = 0; x < w; x++) if (b1[x] < minScore || (second[x] > 0 && b1[x] - second[x] < uniq)) p1[x] = kNone;
      addRow(y - R, -1);
    }
  });
  // Links/Rechts-Prüfung
  parallelFor(h, 32, [&](size_t yy) {
    const int y = (int)yy;
    int32_t* p = disp.row(y); const int32_t* q = dispR.row(y);
    for (int x = 0; x < w; x++) {
      const int d = p[x];
      if (d == kNone) continue;
      const int xr = x - d;
      if (xr < 0 || xr >= w || q[xr] == kNone || std::abs(q[xr] - d) > 1) p[x] = kNone;
    }
  });
}
}  // namespace

void StereoMatcher::compute(const ImageU8& ref, const ImageU8& other, const RigModel& m, const StereoOptions& o, ImageU16& out) {
  search(ref, other, m, o);
  refine(ref, other, m, o, o.step, out);
}

void StereoMatcher::search(const ImageU8& ref, const ImageU8& other, const RigModel& m, const StereoOptions& o) {
  const int W = ref.w, H = ref.h, w = W / 2, h = H / 2;
  double tm = usb::nowSec();
  auto lap = [&](int i) { double n = usb::nowSec(); stageMs_[i] = (float)((n - tm) * 1e3); tm = n; };
  half(ref, a2_); half(other, b2_);
  stats(a2_, sa_, ia_); stats(b2_, sb_, ib_);
  // Suchbereich in halben Pixeln
  float dNear = m.baselineFocal / o.zMin - m.dispOffset, dFar = m.baselineFocal / o.zMax - m.dispOffset;
  int d0 = (int)std::floor(std::min(dNear, dFar) / 2) - 1, d1 = (int)std::ceil(std::max(dNear, dFar) / 2) + 1;
  // Beide Richtungen: Beim Otter sind die Bildausschnitte gegeneinander versetzt (Nahbereich um die halbe Bildbreite), die
  // gemessene Verschiebung ist deshalb im ganzen Arbeitsbereich negativ.
  d0 = std::max(d0, -(w - 2 * R - 2)); d1 = std::min(d1, w - 2 * R - 2);
  searched_ = d1 > d0;
  if (!searched_) return;
  const int bands = (h + kBand - 1) / kBand, tpb = (w + kTile - 1) / kTile;
  // Grobe Suche auf einem Viertel der Auflösung über den ganzen Bereich; sie legt je Kachel fest, wo auf halber Auflösung gesucht
  // wird. Das spart den grössten Teil der Arbeit und hängt nicht vom vorigen Bild ab. (Bei kleinen Bildern ist das Punktmuster
  // auf einem Viertel nicht mehr aufgelöst: dort wird direkt gesucht.)
  const bool coarse = W >= 1000;
  TileMask tiles;
  if (coarse) {
    half(a2_, a4_); half(b2_, b4_);
    stats(a4_, sa4_, ia4_); stats(b4_, sb4_, ib4_);
    lap(0);
    const int wq = a4_.w, hq = a4_.h;
    const int q0 = std::max((int)std::floor(d0 / 2.f) - 1, -(wq - 2 * R - 2)), q1 = std::min((int)std::ceil(d1 / 2.f) + 1, wq - 2 * R - 2);
    Level Lq{&a4_, &b4_, &sa4_, &sb4_, &ia4_, &ib4_};
    searchLevel(Lq, q0, q1, nullptr, 0.5f, o.uniqueness, best4_, bestR4_, disp4_, dispR4_);
    TileMask own; own.init(bands, tpb, d0, d1);
    for (int y = 1; y < hq - 1; y++) {
      const int32_t *p = disp4_.row(y), *pu = disp4_.row(y - 1), *pd = disp4_.row(y + 1);
      const int bi = std::min(bands - 1, 2 * y / kBand);
      for (int x = 1; x < wq - 1; x++) {
        if (p[x] == kNone) continue;
        // Einzelne Fehlzuordnungen der groben Suche würden die Suche unnötig ausweiten: nur Werte mit passenden Nachbarn zählen
        const int d = p[x];
        int n = 0;
        for (const int32_t* r : {pu, p, pd}) for (int k = -1; k <= 1; k++) n += r[x + k] != kNone && std::abs(r[x + k] - d) <= 1;
        if (n < 4) continue;    // das Pixel selbst zählt mit
        own.allow(bi, std::min(tpb - 1, 2 * x / kTile), 2 * d - 3, 2 * d + 3);
      }
    }
    // Nachbarkacheln einbeziehen: Objektränder und kleine Lücken der groben Suche
    tiles.init(bands, tpb, d0, d1);
    for (int b = 0; b < bands; b++) for (int t = 0; t < tpb; t++) {
      uint64_t* w = tiles.tile(b, t);
      for (int db = -1; db <= 1; db++) for (int dt = -1; dt <= 1; dt++) {
        const int bb = b + db, tt = t + dt;
        if (bb < 0 || bb >= bands || tt < 0 || tt >= tpb) continue;
        const uint64_t* q = own.tile(bb, tt);
        for (int i = 0; i < tiles.words; i++) w[i] |= q[i];
      }
    }
  } else lap(0);
  Level Lh{&a2_, &b2_, &sa_, &sb_, &ia_, &ib_};
  searchLevel(Lh, d0, d1, coarse ? &tiles : nullptr, o.minScore * 0.85f, o.uniqueness, best_, bestR_, disp_, dispR_);
  lap(1);
}

void StereoMatcher::refine(const ImageU8& ref, const ImageU8& other, const RigModel& m, const StereoOptions& o, int step, ImageU16& out, int offset) {
  const int W = ref.w, H = ref.h, w = W / 2, h = H / 2;
  const int st = std::max(1, step), off = std::clamp(offset, 0, st - 1);
  if (out.w != W / st || out.h != H / st) out = ImageU16(W / st, H / st);
  if (!searched_ || disp_.w != w || disp_.h != h) { std::fill(out.px.begin(), out.px.end(), 0); coverage_ = 0; meanScore_ = 0; return; }
  double tm = usb::nowSec();
  auto lap = [&](int i) { double n = usb::nowSec(); stageMs_[i] = (float)((n - tm) * 1e3); tm = n; };
  const int wr = o.window / 2;
  const int sl = 2 * std::max(2, st);      // Abstand der Nachbarn für die Flächenneigung: zwei Rasterpunkte (weniger Rauschen in der Neigung)
  std::atomic<long> valid{0};
  std::atomic<long> scoreSum{0};
  ImageF& f0 = full0_;
  if (f0.w != W || f0.h != H) f0 = ImageF(W, H);
  // Gauss-Newton in voller Auflösung mit geneigtem Fenster: I_ref(x+i, y+j) ≈ p * I_oth(x+i-d-gx*i-gy*j) + q, aufgelöst nach d
  // (mit p, q: 3 Unbekannte). false, wenn das Fenster das Bild verlässt oder die Lösung entartet.
  auto gauss = [&](int x, int y, float& d, float gx, float gy, int iters, float& score) -> bool {
    for (int it = 0; it < iters; it++) {
      float sI = 0, sII = 0, sG = 0, sGG = 0, sIG = 0, sA = 0, sAA = 0, sAI = 0, sAG = 0;
      int n = 0;
      for (int j = -wr; j <= wr; j++) {
        const uint8_t* a = ref.row(y + j) + x;
        const uint8_t* b = other.row(y + j);
        const float base = x - d - gy * j;
        for (int i = -wr; i <= wr; i++) {
          const float u = base + i * (1 - gx);
          const int ui = (int)u;
          if (ui < 1 || ui >= W - 2) return false;
          const float t = u - ui, I = b[ui] + t * ((int)b[ui + 1] - b[ui]);
          const float G = 0.5f * ((1 - t) * ((int)b[ui + 1] - b[ui - 1]) + t * ((int)b[ui + 2] - b[ui]));
          const float A = a[i];
          sI += I; sII += I * I; sG += G; sGG += G * G; sIG += I * G; sA += A; sAA += A * A; sAI += A * I; sAG += A * G;
          n++;
        }
      }
      // Residuum r = A - p I - q, dI/dd = -G  ->  A ≈ p I + q - p G δ   ; Unbekannte (p, q, e = pδ)
      const float cII = sII - sI * sI / n, cGG = sGG - sG * sG / n, cIG = sIG - sI * sG / n, cAI = sAI - sA * sI / n, cAG = sAG - sA * sG / n, cAA = sAA - sA * sA / n;
      const float det = cII * cGG - cIG * cIG;
      if (det < 1e-3f * cII * cGG || cII < 1 || cAA < 1) return false;
      const float p = (cAI * cGG - cAG * cIG) / det, e = -(cAG * cII - cAI * cIG) / det;
      if (p < 0.2f || p > 5) return false;
      const float delta = e / p;
      if (std::fabs(delta) > 1.0f) return false;
      d += delta;
      score = cAI / std::sqrt(std::max(1e-3f, cII * cAA));
      if (std::fabs(delta) < 0.05f) break;                 // angekommen: ein weiterer Schritt ändert nichts Messbares
    }
    return true;
  };
  // 1. Startwert je Ausgabepixel: Parabel durch die Bewertungen der halben Auflösung um die gefundene Verschiebung, dann ein
  //    Schritt der Feinrechnung mit ungeneigtem Fenster. Daraus ergibt sich in Schritt 2 die Flächenneigung.
  parallelFor(out.h, 8, [&](size_t yy) {
    const int y = (int)yy * st + off;
    float* o0 = f0.row(y);
    std::fill(o0, o0 + W, 0.f);
    const int yh = std::min(y / 2, h - 1);
    if (y < wr || y >= H - wr || yh < R || yh >= h - R) return;
    const int32_t* dr = disp_.row(yh);
    const int32_t* s1 = sa_.row(yh); const float* v1 = ia_.row(yh);
    const int32_t* s2 = sb_.row(yh); const float* v2 = ib_.row(yh);
    for (int x = off + (std::max(0, wr - off) + st - 1) / st * st; x < W - wr; x += st) {
      const int xh = std::min(x / 2, w - 1);
      if (xh < R || xh >= w - R) continue;
      int d = dr[xh];
      if (d == kNone) {  // Nachbar übernehmen (Lücken von einem Halbpixel schliessen)
        const int l = dr[xh - 1], r = dr[xh + 1];
        if (l != kNone && r != kNone) { if (std::abs(l - r) > 2) continue; d = (l + r) / 2; }
        else if (l != kNone) d = l; else if (r != kNone) d = r; else continue;
      }
      if (v1[xh] == 0) continue;
      float s[3];
      for (int k = 0; k < 3; k++) {
        const int xo = xh - (d + k - 1);
        if (xo < R || xo >= w - R || v2[xo] == 0) { s[k] = -1; continue; }
        int32_t sab = 0;
        for (int j = -R; j <= R; j++) { const uint8_t *a = a2_.row(yh + j) + xh - R, *b = b2_.row(yh + j) + xo - R; for (int i = 0; i < 2 * R + 1; i++) sab += a[i] * b[i]; }
        s[k] = ((float)N * sab - (float)s1[xh] * s2[xo]) * v1[xh] * v2[xo];
      }
      if (std::max(s[0], std::max(s[1], s[2])) < o.minScore * 0.85f) continue;
      float sub;
      if (s[1] >= s[0] && s[1] >= s[2]) { const float den = s[0] - 2 * s[1] + s[2]; sub = s[0] > -1 && s[2] > -1 && den < -1e-6f ? std::clamp(0.5f * (s[0] - s[2]) / den, -0.5f, 0.5f) : 0; }
      else sub = s[0] > s[2] ? -0.75f : 0.75f;          // Gipfel liegt daneben: die Feinrechnung zieht den Rest nach
      float df = 2.f * (d + sub), sc = 0;
      if (x - df - wr - 4 < 0 || x - df + wr + 4 >= W) continue;
      if (!gauss(x, y, df, 0, 0, 1, sc)) continue;
      o0[x] = df + 10000.f;  // Versatz, damit 0 = ungültig eindeutig bleibt
    }
  });
  lap(3);
  // 2. Feinrechnung mit geneigtem Fenster
  const int iters = std::max(1, o.iterations) + 1;      // der letzte Schritt entfällt meist (Abbruch, sobald die Korrektur unter 0.05 px liegt)
  parallelFor(out.h, 8, [&](size_t yy) {
    const int y = (int)yy * st + off;
    uint16_t* dst = out.row((int)yy);
    memset(dst, 0, out.w * 2);
    if (y < wr + sl || y >= H - wr - sl) return;
    long cnt = 0; double ssum = 0;
    for (int k = 0; k < out.w; k++) {
      const int x = k * st + off;
      if (x < wr + sl + 1 || x >= W - wr - sl - 1) continue;
      float d = f0.at(x, y);
      if (d == 0) continue;
      d -= 10000.f;
      // lokale Neigung der Disparität (für geneigte Flächen)
      auto g = [&](int dx, int dy) { float q = f0.at(x + dx, y + dy); return q == 0 ? NAN : q - 10000.f - d; };
      float gx = 0, gy = 0; const float lim = 1.5f * sl;
      { float l = g(-sl, 0), r = g(sl, 0); if (!std::isnan(l) && !std::isnan(r) && std::fabs(l) < lim && std::fabs(r) < lim) gx = (r - l) / (2 * sl); }
      { float l = g(0, -sl), r = g(0, sl); if (!std::isnan(l) && !std::isnan(r) && std::fabs(l) < lim && std::fabs(r) < lim) gy = (r - l) / (2 * sl); }
      gx = std::clamp(gx, -0.7f, 0.7f); gy = std::clamp(gy, -0.7f, 0.7f);
      float score = 0;
      if (!gauss(x, y, d, gx, gy, iters, score) || score < o.minScore) continue;
      // Ausgabe ist die wahre Disparität bf/z (gemessene plus Versatz): so bleiben auch Werte jenseits des Abgleichabstands (d < 0) darstellbar
      float fix = (d + m.dispOffset) * kStereoFix;
      if (fix < 1 || fix > 65534) continue;
      dst[k] = (uint16_t)std::lround(fix);
      cnt++; ssum += score;
    }
    valid += cnt; scoreSum += (long)(ssum * 1000);
  });
  lap(4);
  coverage_ = (float)valid * st * st / (W * H);
  meanScore_ = valid ? scoreSum / 1000.f / valid : 0;
}
}  // namespace scany
