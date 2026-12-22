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

void StereoMatcher::compute(const ImageU8& ref, const ImageU8& other, const RigModel& m, const StereoOptions& o, ImageU16& out) {
  const int W = ref.w, H = ref.h, w = W / 2, h = H / 2;
  const int st = std::max(1, o.step);
  if (out.w != W / st || out.h != H / st) out = ImageU16(W / st, H / st);
  half(ref, a2_); half(other, b2_);
  stats(a2_, sa_, ia_); stats(b2_, sb_, ib_);
  // Suchbereich in halben Pixeln
  float dNear = m.baselineFocal / o.zMin - m.dispOffset, dFar = m.baselineFocal / o.zMax - m.dispOffset;
  int d0 = (int)std::floor(std::min(dNear, dFar) / 2) - 1, d1 = (int)std::ceil(std::max(dNear, dFar) / 2) + 1;
  d0 = std::max(d0, -w / 4); d1 = std::min(d1, w - 2 * R - 2);
  if (d1 <= d0) { std::fill(out.px.begin(), out.px.end(), 0); coverage_ = 0; return; }
  const int D = d1 - d0 + 1;
  if (best_.w != w || best_.h != h) { best_ = ImageF(w, h); bestR_ = ImageF(w, h); disp_ = Image<int32_t>(w, h); dispR_ = Image<int32_t>(w, h); sub_ = ImageF(w, h); }

  // Zeilenbänder; Spaltensummen je Disparität werden gleitend aktualisiert
  const int bands = (h + kBand - 1) / kBand, d0Full = d0, DFull = D;
  bool prior = o.usePrior && (int)priorLo_.size() == bands && ++priorAge_ % 8 != 0;  // jedes 8. Bild vollständig suchen
  parallelFor(bands, 1, [&](size_t bi) {
    const size_t y0 = bi * kBand, y1 = std::min<size_t>(h, y0 + kBand);
    int d0 = d0Full, D = DFull;
    if (prior) {
      int lo = INT32_MAX, hi = INT32_MIN;
      for (int k = std::max(0, (int)bi - 1); k <= std::min(bands - 1, (int)bi + 1); k++) if (priorLo_[k] <= priorHi_[k]) { lo = std::min(lo, priorLo_[k]); hi = std::max(hi, priorHi_[k]); }
      if (lo <= hi) { lo = std::max(lo - 5, d0Full); hi = std::min(hi + 5, d0Full + DFull - 1); if (hi > lo) { d0 = lo; D = hi - lo + 1; } }
    }
    std::vector<int32_t> col((size_t)D * w, 0);
    std::vector<float> sc(w), second(w);
    std::vector<int32_t> tmp(w);
    auto addRow = [&](int y, int sign) {
      const uint8_t *a = a2_.row(y), *b = b2_.row(y);
      for (int k = 0; k < D; k++) {
        int d = d0 + k;
        int32_t* c = &col[(size_t)k * w];
        int xs = std::max(0, d), xe = std::min(w, w + d);
        const uint8_t* bb = b - d;
        if (sign > 0) for (int x = xs; x < xe; x++) c[x] += a[x] * bb[x];
        else for (int x = xs; x < xe; x++) c[x] -= a[x] * bb[x];
      }
    };
    int ya = std::max<int>((int)y0, R), yb = std::min<int>((int)y1, h - R);
    for (int y = (int)y0; y < (int)y1; y++) {
      float *b1 = best_.row(y), *b2 = bestR_.row(y);
      int32_t *p1 = disp_.row(y), *p2 = dispR_.row(y);
      for (int x = 0; x < w; x++) { b1[x] = b2[x] = -1; p1[x] = p2[x] = kNone; }
    }
    if (ya >= yb) return;
    for (int k = -R; k < R; k++) addRow(ya + k, 1);
    for (int y = ya; y < yb; y++) {
      addRow(y + R, 1);
      float *b1 = best_.row(y), *b2 = bestR_.row(y);
      int32_t *p1 = disp_.row(y), *p2 = dispR_.row(y);
      const int32_t *s1 = sa_.row(y), *s2 = sb_.row(y);
      const float *v1 = ia_.row(y), *v2 = ib_.row(y);
      std::fill(second.begin(), second.end(), -1.f);
      for (int k = 0; k < D; k++) {
        int d = d0 + k;
        const int32_t* c = &col[(size_t)k * w];
        int xs = std::max(R, d + R), xe = std::min(w - R, w - R + d);
        if (xs >= xe) continue;
        for (int x = xs; x < xe; x++) tmp[x] = c[x - 3] + c[x - 2] + c[x - 1] + c[x] + c[x + 1] + c[x + 2] + c[x + 3];
        const int32_t* s2d = s2 - d; const float* v2d = v2 - d;
        for (int x = xs; x < xe; x++) sc[x] = ((float)N * tmp[x] - (float)s1[x] * s2d[x]) * v1[x] * v2d[x];
        const int32_t dd = d;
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
        float* b2d = b2 - d; int32_t* p2d = p2 - d;
        for (int x = xs; x < xe; x++) { float s = sc[x]; bool g = s > b2d[x]; b2d[x] = g ? s : b2d[x]; p2d[x] = g ? dd : p2d[x]; }
      }
      // Eindeutigkeit + Mindestgüte
      for (int x = 0; x < w; x++) if (b1[x] < o.minScore * 0.85f || (second[x] > 0 && b1[x] - second[x] < o.uniqueness)) p1[x] = kNone;
      addRow(y - R, -1);
    }
  });
  // Links/Rechts-Prüfung
  parallelFor(h, 32, [&](size_t yy) {
    int y = (int)yy;
    float* s = sub_.row(y);
    for (int x = 0; x < w; x++) {
      int d = disp_.at(x, y);
      s[x] = NAN;
      if (d == kNone) continue;
      int xr = x - d;
      if (xr < 0 || xr >= w) continue;
      int r = dispR_.at(xr, y);
      if (r != kNone && std::abs(r - d) <= 1) s[x] = 2.f * d;   // Vollbild-Pixel
    }
  });

  // Disparitätsbereich je Band für das nächste Bild (1- und 99-%-Punkt)
  priorLo_.assign(bands, 1); priorHi_.assign(bands, 0);
  parallelFor(bands, 1, [&](size_t bi) {
    std::vector<int> v;
    for (int y = (int)bi * kBand; y < std::min(h, (int)(bi + 1) * kBand); y += 2) for (int x = 0; x < w; x += 2) if (!std::isnan(sub_.at(x, y))) v.push_back(disp_.at(x, y));
    if (v.size() < 60) return;
    size_t a = v.size() / 100, b = v.size() - 1 - a;
    std::nth_element(v.begin(), v.begin() + a, v.end()); priorLo_[bi] = v[a];
    std::nth_element(v.begin(), v.begin() + b, v.end()); priorHi_[bi] = v[b];
  });

  // Verfeinerung in voller Auflösung: ZNCC-Suche ±2, Parabel, dann Gauss-Newton mit geneigtem Fenster
  const int wr = o.window / 2, nWin = (2 * wr + 1) * (2 * wr + 1);
  std::atomic<long> valid{0};
  std::atomic<long> scoreSum{0};
  ImageF& f0 = full0_;
  if (f0.w != W || f0.h != H) f0 = ImageF(W, H);
  parallelFor((H + st - 1) / st, 8, [&](size_t yy) {
    int y = (int)yy * st;
    float* o0 = f0.row(y);
    std::fill(o0, o0 + W, 0.f);
    if (y < wr || y >= H - wr) return;
    int yh = std::min(y / 2, h - 1);
    for (int x = (wr + st - 1) / st * st; x < W - wr; x += st) {
      int xh = std::min(x / 2, w - 1);
      float g = sub_.at(xh, yh);
      if (std::isnan(g)) {  // Nachbar übernehmen (Lücken von einem Halbpixel schliessen)
        float q = NAN;
        if (xh > 0 && !std::isnan(sub_.at(xh - 1, yh))) q = sub_.at(xh - 1, yh);
        if (xh < w - 1 && !std::isnan(sub_.at(xh + 1, yh))) q = std::isnan(q) ? sub_.at(xh + 1, yh) : std::fabs(q - sub_.at(xh + 1, yh)) < 3 ? 0.5f * (q + sub_.at(xh + 1, yh)) : NAN;
        if (std::isnan(q)) continue;
        g = q;
      }
      int dc = (int)std::lround(g);
      if (x - dc - wr - 3 < 0 || x - dc + wr + 3 >= W) continue;
      // Summen des Referenzfensters
      int sa = 0, saa = 0, sb[5] = {}, sbb[5] = {}, sab[5] = {};
      for (int dy = -wr; dy <= wr; dy++) {
        const uint8_t* a = ref.row(y + dy) + x - wr;
        const uint8_t* b = other.row(y + dy) + x - wr - dc;
        for (int i = 0; i < 2 * wr + 1; i++) { sa += a[i]; saa += a[i] * a[i]; }
        for (int k = 0; k < 5; k++) {
          const uint8_t* bb = b + k - 2;    // Verschiebung +k-2 im anderen Bild = Disparität dc-(k-2)
          int s1 = 0, s2 = 0, s3 = 0;
          for (int i = 0; i < 2 * wr + 1; i++) { s1 += bb[i]; s2 += bb[i] * bb[i]; s3 += a[i] * bb[i]; }
          sb[k] += s1; sbb[k] += s2; sab[k] += s3;
        }
      }
      float va = (float)nWin * saa - (float)sa * sa;
      if (va < (float)nWin * nWin * 4) continue;
      float s[5]; int bk = -1; float bs = -1;
      for (int k = 0; k < 5; k++) {
        float vb = (float)nWin * sbb[k] - (float)sb[k] * sb[k];
        s[k] = vb > 0 ? ((float)nWin * sab[k] - (float)sa * sb[k]) / std::sqrt(va * vb) : -1;
        if (s[k] > bs) { bs = s[k]; bk = k; }
      }
      if (bs < o.minScore || bk == 0 || bk == 4) continue;
      float den = s[bk - 1] - 2 * s[bk] + s[bk + 1], sub = den < -1e-6f ? std::clamp(0.5f * (s[bk - 1] - s[bk + 1]) / den, -0.5f, 0.5f) : 0;
      o0[x] = dc - (bk - 2 + sub) + 10000.f;  // Versatz, damit 0 = ungültig eindeutig bleibt
    }
  });
  parallelFor(H / st, 8, [&](size_t yy) {
    int y = (int)yy * st;
    uint16_t* dst = out.row((int)yy);
    memset(dst, 0, out.w * 2);
    if (y < wr + 2 || y >= H - wr - 2) return;
    long cnt = 0; double ssum = 0;
    for (int x = (wr + 1 + st) / st * st; x < W - wr - 2; x += st) {
      float d = f0.at(x, y);
      if (d == 0) continue;
      d -= 10000.f;
      // lokale Neigung der Disparität (für geneigte Flächen)
      auto g = [&](int dx, int dy) { float q = f0.at(x + dx, y + dy); return q == 0 ? NAN : q - 10000.f - d; };
      float gx = 0, gy = 0;
      { float l = g(-2, 0), r = g(2, 0); if (!std::isnan(l) && !std::isnan(r) && std::fabs(l) < 3 && std::fabs(r) < 3) gx = (r - l) / 4; }
      { float l = g(0, -2), r = g(0, 2); if (!std::isnan(l) && !std::isnan(r) && std::fabs(l) < 3 && std::fabs(r) < 3) gy = (r - l) / 4; }
      gx = std::clamp(gx, -0.7f, 0.7f); gy = std::clamp(gy, -0.7f, 0.7f);
      float score = 0;
      bool ok = true;
      for (int it = 0; it < o.iterations && ok; it++) {
        // I_ref(x+i, y+j) ≈ p * I_oth(x+i-d-gx*i-gy*j) + q ; Auflösung nach d mit p,q (3 Unbekannte)
        float sI = 0, sII = 0, sG = 0, sGG = 0, sIG = 0, sA = 0, sAA = 0, sAI = 0, sAG = 0;
        int n = 0;
        for (int j = -wr; j <= wr && ok; j++) {
          const uint8_t* a = ref.row(y + j) + x;
          const uint8_t* b = other.row(y + j);
          float base = x - d - gy * j;
          for (int i = -wr; i <= wr; i++) {
            float u = base + i * (1 - gx);
            int ui = (int)u;
            if (ui < 1 || ui >= W - 2) { ok = false; break; }
            float t = u - ui, I = b[ui] + t * ((int)b[ui + 1] - b[ui]);
            float G = 0.5f * ((1 - t) * ((int)b[ui + 1] - b[ui - 1]) + t * ((int)b[ui + 2] - b[ui]));
            float A = a[i];
            sI += I; sII += I * I; sG += G; sGG += G * G; sIG += I * G; sA += A; sAA += A * A; sAI += A * I; sAG += A * G;
            n++;
          }
        }
        if (!ok) break;
        // Residuum r = A - p I - q, dI/dd = -G  ->  A ≈ p I + q - p G δ   ; Unbekannte (p, q, e = pδ)
        float cII = sII - sI * sI / n, cGG = sGG - sG * sG / n, cIG = sIG - sI * sG / n, cAI = sAI - sA * sI / n, cAG = sAG - sA * sG / n, cAA = sAA - sA * sA / n;
        float det = cII * cGG - cIG * cIG;
        if (det < 1e-3f * cII * cGG || cII < 1) { ok = false; break; }
        float p = (cAI * cGG - cAG * cIG) / det, e = -(cAG * cII - cAI * cIG) / det;
        if (p < 0.2f || p > 5) { ok = false; break; }
        float delta = e / p;
        if (std::fabs(delta) > 1.0f) { ok = false; break; }
        d += delta;
        score = cAI / std::sqrt(std::max(1e-3f, cII * cAA));
      }
      if (!ok || score < o.minScore) continue;
      float fix = d * kStereoFix;
      if (fix < 1 || fix > 65534) continue;
      dst[x / st] = (uint16_t)std::lround(fix);
      cnt++; ssum += score;
    }
    valid += cnt; scoreSum += (long)(ssum * 1000);
  });
  coverage_ = (float)valid * st * st / (W * H);
  meanScore_ = valid ? scoreSum / 1000.f / valid : 0;
}
}  // namespace scany
