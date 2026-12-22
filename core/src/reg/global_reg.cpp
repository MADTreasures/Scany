// Globale Registrierung ohne Startwert: FPFH-Merkmale, geometrisch konsistente Zuordnungen
// (Verträglichkeit zweiter Ordnung statt Zufallsstichproben -> deterministisch), Prüfung und ICP.
// Außerdem: Marker-Zuordnung nur über Abstände.
#include <Eigen/Dense>
#include <algorithm>
#include <bit>
#include <cmath>
#include <mutex>
#include <numeric>

#include "base/log.h"
#include "reg/reg_internal.h"

namespace scany {
namespace {
using regi::KdTree;
constexpr int FD = 33;
using FeatMat = Eigen::Matrix<float, FD, Eigen::Dynamic>;

struct Level {
  PointCloud c;
  FeatMat F;
  std::unique_ptr<KdTree> tree;
};

// FPFH (Rusu 2009) mit Radius rad; Ergebnis hellinger-normiert
void computeFpfh(Level& L, float rad) {
  const int n = (int)L.c.size();
  const auto& P = L.c.P;
  const auto& N = L.c.N;
  constexpr int K = 90;
  std::vector<uint32_t> nb((size_t)n * K);
  std::vector<float> nd((size_t)n * K);
  std::vector<int> cnt(n);
  Eigen::Matrix<float, FD, Eigen::Dynamic> S = FeatMat::Zero(FD, n);
  parallelFor(n, 64, [&](size_t i) {
    uint32_t* id = &nb[i * K];
    float* d2 = &nd[i * K];
    cnt[i] = L.tree->knn(P[i], K, rad * rad, id, d2);
    float* h = S.data() + i * FD;
    int used = 0;
    for (int k = 0; k < cnt[i]; k++) {
      const uint32_t j = id[k];
      if (j == i || !(d2[k] > 0)) continue;
      Vec3f d = P[j] - P[i];
      d /= std::sqrt(d2[k]);
      Vec3f ns = N[i], nt = N[j];
      float a = ns.dot(d), b = nt.dot(d);
      if (std::fabs(a) < std::fabs(b)) { std::swap(ns, nt); d = -d; a = -b; }  // Quelle = Punkt mit kleinerem Winkel
      Vec3f v = d.cross(ns);
      const float vl = v.norm();
      if (vl < 1e-6f) continue;
      v /= vl;
      const Vec3f w = ns.cross(v);
      const float f1 = v.dot(nt), f2 = a, f3 = std::atan2(w.dot(nt), ns.dot(nt));
      auto bin = [](float x) { return std::clamp((int)(x * 11), 0, 10); };
      h[bin((f1 + 1) * 0.5f)]++;
      h[11 + bin((f2 + 1) * 0.5f)]++;
      h[22 + bin((f3 + (float)M_PI) / (2 * (float)M_PI))]++;
      used++;
    }
    if (used) for (int q = 0; q < FD; q++) h[q] /= used;
  });
  L.F.resize(FD, n);
  parallelFor(n, 64, [&](size_t i) {
    Eigen::Matrix<float, FD, 1> f = Eigen::Matrix<float, FD, 1>::Zero();
    float sw = 0;
    for (int k = 0; k < cnt[i]; k++) {
      const uint32_t j = nb[i * K + k];
      if (j == i) continue;
      const float w = 1.f / std::max(std::sqrt(nd[i * K + k]), 0.2f * rad);
      f += w * S.col(j);
      sw += w;
    }
    if (sw > 0) f /= sw;
    f += S.col(i);
    for (int b = 0; b < 3; b++) {
      const float s = f.segment<11>(11 * b).sum();
      if (s > 0) f.segment<11>(11 * b) /= s;
    }
    L.F.col(i) = f.cwiseSqrt();
  });
}

// Die K ähnlichsten Spalten von B zu jeder Spalte von A
void matchFeatures(const FeatMat& A, const FeatMat& B, int K, std::vector<int>& idx, std::vector<float>& dist) {
  const int n = (int)A.cols(), m = (int)B.cols();
  idx.assign((size_t)n * K, -1);
  dist.assign((size_t)n * K, 1e30f);
  const Eigen::VectorXf nb = B.colwise().squaredNorm();
  const int BL = 64;
  parallelFor((n + BL - 1) / BL, 1, [&](size_t blk) {
    const int a = (int)blk * BL, c = std::min(BL, n - a);
    const Eigen::MatrixXf D = B.transpose() * A.middleCols(a, c);
    for (int j = 0; j < c; j++) {
      const float na = A.col(a + j).squaredNorm();
      int* id = &idx[(size_t)(a + j) * K];
      float* dd = &dist[(size_t)(a + j) * K];
      const float* col = D.data() + (size_t)j * m;
      for (int i = 0; i < m; i++) {
        const float d = na + nb[i] - 2 * col[i];
        if (d >= dd[K - 1]) continue;
        int q = K - 1;
        while (q > 0 && dd[q - 1] > d) { dd[q] = dd[q - 1]; id[q] = id[q - 1]; q--; }
        dd[q] = d;
        id[q] = i;
      }
    }
  });
}

struct Hyp {
  PoseD T;
  float score = 0;
};

bool similar(const PoseD& A, const PoseD& B, const Vec3d& ctr, double dt, double dr) {
  if ((A * ctr - B * ctr).norm() > dt) return false;
  const double c = ((A.linear().transpose() * B.linear()).trace() - 1) * 0.5;
  return std::acos(std::clamp(c, -1.0, 1.0)) < dr;
}

std::vector<Hyp> findHypotheses(const Level& A, const Level& B, float v, int maxHyp) {
  const int na = (int)A.c.size(), nb = (int)B.c.size();
  constexpr int K = 4;
  std::vector<int> ab, ba;
  std::vector<float> dab, dba;
  matchFeatures(A.F, B.F, K, ab, dab);
  matchFeatures(B.F, A.F, K, ba, dba);
  struct Corr { int a, b; float q; };
  std::vector<Corr> C;
  for (int i = 0; i < na; i++)
    for (int k = 0; k < K; k++) {
      const int j = ab[i * K + k];
      if (j < 0) continue;
      int rank = -1;
      for (int q = 0; q < K; q++) if (ba[j * K + q] == i) rank = q;
      if (rank < 0 && k > 0) continue;
      // Güte: Rang in beiden Richtungen + Abstand
      C.push_back({i, j, (float)(rank < 0 ? 6 : k + rank) + 4 * std::sqrt(std::max(0.f, dab[i * K + k]))});
    }
  const size_t maxC = 4096;
  if (C.size() > maxC) {
    std::nth_element(C.begin(), C.begin() + maxC, C.end(), [](const Corr& x, const Corr& y) { return x.q < y.q; });
    C.resize(maxC);
  }
  const int n = (int)C.size();
  std::vector<Hyp> hyps;
  if (n < 6) return hyps;
  const int W = (n + 63) / 64;
  std::vector<uint64_t> M((size_t)n * W, 0);
  std::vector<Vec3f> pa(n), pb(n), ma(n), mb(n);
  for (int i = 0; i < n; i++) { pa[i] = A.c.P[C[i].a]; pb[i] = B.c.P[C[i].b]; ma[i] = A.c.N[C[i].a]; mb[i] = B.c.N[C[i].b]; }
  const float tol = 1.0f * v, dmin = 3 * v;
  std::vector<int> deg(n, 0);
  parallelFor(n, 32, [&](size_t i) {
    uint64_t* row = &M[i * W];
    int c = 0;
    for (int j = 0; j < n; j++) {
      const Vec3f da = pa[j] - pa[i], db = pb[j] - pb[i];
      const float la = da.norm(), lb = db.norm();
      if (std::fabs(la - lb) > tol || la < dmin || lb < dmin) continue;
      if (std::fabs(ma[i].dot(ma[j]) - mb[i].dot(mb[j])) > 0.3f) continue;
      if (std::fabs(ma[i].dot(da) / la - mb[i].dot(db) / lb) > 0.25f) continue;
      if (std::fabs(ma[j].dot(da) / la - mb[j].dot(db) / lb) > 0.25f) continue;
      row[j >> 6] |= 1ull << (j & 63);
      c++;
    }
    deg[i] = c;
  });
  // Für jede Zuordnung als Keim: gemeinsame verträgliche Partner zählen, die besten 24 liefern eine Lage
  std::vector<Hyp> all(n);
  parallelRange(n, 8, [&](size_t s0, size_t s1) {
    std::vector<std::pair<int, int>> sc;
    std::vector<Vec3f> x, y;
    std::vector<int> stamp(na, -1);
    int st = 0;
    for (size_t i = s0; i < s1; i++) {
      if (deg[i] < 5) continue;
      const uint64_t* ri = &M[i * W];
      sc.clear();
      for (int w = 0; w < W; w++) {
        uint64_t bits = ri[w];
        while (bits) {
          const int j = w * 64 + std::countr_zero(bits);
          bits &= bits - 1;
          const uint64_t* rj = &M[(size_t)j * W];
          int c = 0;
          for (int q = 0; q < W; q++) c += std::popcount(ri[q] & rj[q]);
          sc.push_back({-c, j});
        }
      }
      const size_t top = std::min<size_t>(24, sc.size());
      std::partial_sort(sc.begin(), sc.begin() + top, sc.end());
      x.assign(1, pa[i]);
      y.assign(1, pb[i]);
      for (size_t k = 0; k < top; k++) { x.push_back(pa[sc[k].second]); y.push_back(pb[sc[k].second]); }
      PoseD T;
      if (!regi::kabsch(x, y, nullptr, T)) continue;
      int best = 0;
      for (int iter = 0; iter < 3; iter++) {
        const Mat3f R = T.linear().cast<float>();
        const Vec3f t = T.translation().cast<float>();
        const float r2 = (iter == 0 ? 4.f : 2.25f) * v * v;
        x.clear();
        y.clear();
        int uniq = 0;
        st++;
        for (int j = 0; j < n; j++) {
          if ((R * pa[j] + t - pb[j]).squaredNorm() > r2 || (R * ma[j]).dot(mb[j]) < 0.7f) continue;
          x.push_back(pa[j]);
          y.push_back(pb[j]);
          if (stamp[C[j].a] != st) { stamp[C[j].a] = st; uniq++; }
        }
        PoseD T2;
        if (uniq < 5 || uniq < best || !regi::kabsch(x, y, nullptr, T2)) break;
        best = uniq;
        T = T2;
      }
      all[i].T = T;
      all[i].score = (float)best;
    }
  });
  std::vector<int> ord(n);
  std::iota(ord.begin(), ord.end(), 0);
  std::stable_sort(ord.begin(), ord.end(), [&](int a, int b) { return all[a].score > all[b].score; });
  const Vec3d ctr = bboxOf(A.c.P).center().cast<double>();
  for (int o : ord) {
    if (all[o].score < 5 || (int)hyps.size() >= maxHyp) break;
    bool dup = false;
    for (auto& h : hyps) if (similar(h.T, all[o].T, ctr, 3 * v, 0.15)) { dup = true; break; }
    if (!dup) hyps.push_back(all[o]);
  }
  (void)nb;
  return hyps;
}

struct Eval { float loose = 0, tight = 0, score = 0; };  // Anteile an der Stichprobe
Eval evaluate(const PointCloud& S, const regi::IcpTarget& D, const PoseD& T, float rad, float tau, size_t maxN) {
  const size_t n = S.size(), m = std::min(n, maxN);
  const Mat3f R = T.linear().cast<float>();
  const Vec3f t = T.translation().cast<float>();
  std::vector<float> f(m, 0.f);  // 0 = kein Partner, sonst 1 + Güte (0..1)
  const float it2 = 0.5f / (tau * tau);
  parallelFor(m, 128, [&](size_t k) {
    const size_t i = k * n / m;
    const Vec3f q = R * S.P[i] + t;
    const int j = D.tree->nearest(q, rad * rad, nullptr);
    if (j < 0) return;
    const float cs = (R * S.N[i]).dot(D.c.N[j]);
    // Gegenläufige Normalen am selben Ort = Widerspruch, zählt nur als "in der Nähe"
    f[k] = 1;
    const float r = D.c.N[j].dot(q - D.c.P[j]);
    f[k] += std::exp(-r * r * it2) * std::clamp((cs - 0.6f) * 4.f, 0.f, 1.f);
  });
  Eval e;
  for (auto x : f) if (x > 0) { e.loose += 1; e.tight += x - 1; }
  e.score = e.loose > 0 ? e.tight * e.tight / e.loose / m : 0;
  e.loose /= m;
  e.tight /= m;
  return e;
}
}  // namespace

RegResult registerGlobal(const PointCloud& src, const PointCloud& dst, const Progress& p) {
  RegResult best;
  if (src.size() < 50 || dst.size() < 50) {
    LOGW("global", "Zu wenige Punkte für die automatische Ausrichtung (%zu/%zu)", src.size(), dst.size());
    return best;
  }
  const char* stage = "Scans werden automatisch ausgerichtet";
  report(p, 0, stage);
  // Mittlere Auflösung für Normalen, ICP und Prüfung
  const size_t midN = 60000;
  PointCloud S;
  regi::thinToCount(regi::finiteOnly(src), midN, S);
  const bool sn = S.N.size() == S.P.size() && !S.empty();
  float noiseS = 0, noiseD = 0;
  {
    PointCloud tmp;
    tmp.P = S.P;
    regi::pcaNormals(tmp, 16, !sn, &noiseS);
    if (!sn) S.N = tmp.N;
  }
  PointCloud Dm;
  regi::thinToCount(regi::finiteOnly(dst), midN, Dm);
  const bool dn = Dm.N.size() == Dm.P.size() && !Dm.empty();
  {
    PointCloud tmp;
    tmp.P = Dm.P;
    regi::pcaNormals(tmp, 16, !dn, &noiseD);
    if (!dn) Dm.N = tmp.N;
  }
  if (S.size() < 50 || Dm.size() < 50) return best;
  report(p, 0.08f, stage);
  const float diag = std::min(bboxOf(S.P).diag(), bboxOf(Dm.P).diag());
  if (!(diag > 0)) return best;
  auto D = regi::prepareTarget(Dm, midN * 2, false);
  const float spS = regi::medianSpacing(S.P, KdTree(S.P));
  const float tau = std::max(1.5f * std::hypot(noiseS, noiseD), 0.0012f * diag);  // Standardabweichung der Passung
  const Vec3d ctr = bboxOf(S.P).center().cast<double>();

  const float div[4] = {55, 36, 80, 26};
  const int flips = (sn && dn) ? 1 : 2;  // geschätzte Normalen: Vorzeichen kann je Wolke vertauscht sein
  struct Final { PoseD T; Eval e; RegResult r; regi::IcpDiag g; float rel = 0; float q = 0; };
  Final fin;
  float second = 0;
  bool have = false, sure = false;
  int att = 0;
  const int nAtt = 4 * flips;
  for (int lv = 0; lv < 4 && !sure; lv++)
    for (int fl = 0; fl < flips && !sure; fl++, att++) {
      const float f0 = 0.08f + 0.85f * att / nAtt, f1 = 0.85f / nAtt;
      const float v = std::max(diag / div[lv], 2.0f * std::max(spS, D->spacing));
      Level A, B;
      A.c = regi::voxelThin(S, v);
      B.c = regi::voxelThin(Dm, v);
      if (fl) for (auto& n : A.c.N) n = -n;
      A.tree = std::make_unique<KdTree>(A.c.P);
      B.tree = std::make_unique<KdTree>(B.c.P);
      if (A.c.size() < 30 || B.c.size() < 30) continue;
      computeFpfh(A, 5 * v);
      computeFpfh(B, 5 * v);
      report(p, f0 + 0.3f * f1, stage);
      auto thinFeat = [](Level& L, size_t mx) {  // gleichmäßige Auswahl
        const size_t n = L.c.size();
        if (n <= mx) return;
        PointCloud c;
        FeatMat F(FD, mx);
        for (size_t i = 0; i < mx; i++) {
          const size_t j = i * n / mx;
          c.P.push_back(L.c.P[j]);
          c.N.push_back(L.c.N[j]);
          F.col(i) = L.F.col(j);
        }
        L.c = std::move(c);
        L.F.swap(F);
        L.tree.reset();
      };
      thinFeat(A, 9000);
      thinFeat(B, 9000);
      std::vector<Hyp> hyps = findHypotheses(A, B, v, 80);
      report(p, f0 + 0.6f * f1, stage);
      if (hyps.empty()) continue;
      PointCloud Sf;
      const PointCloud* Suse = &S;
      if (fl) { Sf = S; for (auto& n : Sf.N) n = -n; Suse = &Sf; }
      // grobe geometrische Prüfung aller Lagen
      for (auto& h : hyps) {
        const Eval e = evaluate(*Suse, *D, h.T, 1.5f * v, 0.35f * v, 1200);
        h.score = e.tight * (0.5f + 0.5f * e.tight / std::max(e.loose, 1e-6f));
      }
      std::stable_sort(hyps.begin(), hyps.end(), [](const Hyp& a, const Hyp& b) { return a.score > b.score; });
      const float sizeRatio = (float)A.c.size() / std::max<size_t>(1, std::min(A.c.size(), B.c.size()));
      std::vector<Final> fs;
      const size_t nf = std::min<size_t>(hyps.size(), 14);
      for (size_t k = 0; k < nf; k++) {
        report(p, f0 + f1 * (0.6f + 0.4f * k / nf), stage);
        Final f;
        IcpOptions o;
        o.maxDist = 2 * v;
        o.iterations = 25;
        o.trim = 0.95f;
        f.r = regi::icpPrepared(*Suse, *D, regi::toFloat(hyps[k].T), o, &f.g, {}, 2500);
        f.T = regi::toDouble(f.r.T);
        f.e = evaluate(*Suse, *D, f.T, 1.2f * v, tau, 4000);
        f.rel = std::min(1.f, f.e.tight * sizeRatio);
        f.q = f.e.tight * f.e.tight / std::max(f.e.loose, 1e-6f) * sizeRatio;
        fs.push_back(std::move(f));
      }
      std::stable_sort(fs.begin(), fs.end(), [](const Final& a, const Final& b) { return a.q > b.q; });
      for (auto& f : fs) {
        if (!have || f.q > fin.q) {
          if (have && !similar(f.T, fin.T, ctr, 2 * v, 0.1)) second = std::max(second, fin.q);
          fin = f;
          have = true;
        } else if (!similar(f.T, fin.T, ctr, 2 * v, 0.1)) second = std::max(second, f.q);
      }
      sure = have && fin.rel > 0.18f && fin.e.tight > 0.7f * fin.e.loose && second < 0.6f * fin.q;
      LOGD("global", "Raster %.2f mm: %zu/%zu Punkte, %zu Lagen, beste: Überlappung %.2f, passend %.2f, Zweitbeste %.2f",
           v, A.c.size(), B.c.size(), hyps.size(), fin.e.loose, fin.e.tight / std::max(fin.e.loose, 1e-6f), second / std::max(fin.q, 1e-6f));
    }
  if (!have) {
    LOGW("global", "Keine übereinstimmenden Formmerkmale gefunden");
    return best;
  }
  report(p, 0.94f, stage);
  // Feinausrichtung mit vollen Daten
  IcpOptions o;
  o.maxDist = std::max({diag / 100, 3 * D->spacing, 4 * tau});
  o.iterations = 40;
  regi::IcpDiag dg;
  auto Df = dst.size() > Dm.size() ? regi::prepareTarget(dst, 300000, false) : D;
  RegResult r = regi::icpPrepared(src, *Df, regi::toFloat(fin.T), o, &dg, {}, 30000);
  const bool pass = fin.rel > 0.10f && fin.e.tight > 0.55f * fin.e.loose;
  if (!pass) LOGW("global", "Keine sichere Übereinstimmung (Überlappung %.0f %%, passend %.0f %%)", 100 * fin.e.loose, 100 * fin.e.tight / std::max(fin.e.loose, 1e-6f));
  else if (second > 0.9f * fin.q) LOGW("global", "Ausrichtung mehrdeutig (symmetrische Form?) – Ergebnis bitte prüfen");
  // Schwach bestimmte Form (z. B. fast kugelig): Die eindeutige, dicht passende Lage aus der Suche genügt als Beleg; echte Ebenen liegen unter 1e-4
  if (!r.ok && dg.degenerate && dg.minEig > 1e-4 && dg.overlap >= 0.15f && r.rmse < 0.2f * o.maxDist && fin.e.tight > 0.7f * fin.e.loose && second < 0.6f * fin.q) r.ok = true;
  r.ok = r.ok && pass;
  report(p, 1, stage);
  return r;
}

// ---------------------------------------------------------------------------------------------
RegResult registerMarkers(const std::vector<Vec3f>& src, const std::vector<Vec3f>& dst, float tol) {
  RegResult res;
  const int ns = (int)src.size(), nd = (int)dst.size();
  if (ns < 3 || nd < 3) return res;
  if (!(tol > 0)) tol = 1;
  // Zielpaare nach Abstand sortiert
  struct DP { float d; int i, j; };
  std::vector<DP> dp;
  dp.reserve((size_t)nd * (nd - 1));
  std::vector<float> dd((size_t)nd * nd, 0), ds((size_t)ns * ns, 0);
  for (int i = 0; i < nd; i++) for (int j = 0; j < nd; j++) {
    dd[(size_t)i * nd + j] = (dst[i] - dst[j]).norm();
    if (i != j) dp.push_back({dd[(size_t)i * nd + j], i, j});
  }
  std::sort(dp.begin(), dp.end(), [](const DP& a, const DP& b) { return a.d < b.d || (a.d == b.d && (a.i < b.i || (a.i == b.i && a.j < b.j))); });
  for (int i = 0; i < ns; i++) for (int j = 0; j < ns; j++) ds[(size_t)i * ns + j] = (src[i] - src[j]).norm();

  // Dreiecke der Quelle: bevorzugt unter räumlichen Nachbarn (gemeinsam sichtbare Marker liegen beieinander)
  struct Tri { int a, b, c; float q; };
  std::vector<Tri> tris;
  auto addTri = [&](int a, int b, int c) {
    const Vec3f u = src[b] - src[a], v = src[c] - src[a], w = src[c] - src[b];
    const float lmax = std::max({u.norm(), v.norm(), w.norm()});
    if (!(lmax > 2 * tol)) return;
    const float h = u.cross(v).norm() / lmax;  // Höhe über der längsten Seite
    if (h < 2 * tol && h < 0.1f * lmax) return;
    if (h < 1.0f * tol) return;
    int o[3] = {a, b, c};
    // längste Seite zuerst: seltener Abstand -> wenige Kandidaten
    if (v.norm() >= u.norm() && v.norm() >= w.norm()) { o[0] = a; o[1] = c; o[2] = b; }
    else if (w.norm() >= u.norm() && w.norm() >= v.norm()) { o[0] = b; o[1] = c; o[2] = a; }
    tris.push_back({o[0], o[1], o[2], h});
  };
  if (ns <= 26) {
    for (int a = 0; a < ns; a++) for (int b = a + 1; b < ns; b++) for (int c = b + 1; c < ns; c++) addTri(a, b, c);
  } else {
    uint64_t s = 0x1234567887654321ull;
    auto rnd = [&] { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; };
    std::vector<int> ord(ns);
    for (int a = 0; a < ns; a++) {
      std::iota(ord.begin(), ord.end(), 0);
      const int kn = std::min(ns, 13);
      std::partial_sort(ord.begin(), ord.begin() + kn, ord.end(), [&](int x, int y) { return ds[(size_t)a * ns + x] < ds[(size_t)a * ns + y]; });
      for (int t = 0; t < std::max(12, 3000 / ns); t++) {
        const int b = ord[1 + rnd() % (kn - 1)], c = ord[1 + rnd() % (kn - 1)];
        if (b != c && b != a && c != a) addTri(a, b, c);
      }
    }
  }
  if (tris.empty()) { LOGW("marker", "Marker liegen auf einer Linie – Ausrichtung nicht eindeutig"); return res; }
  std::stable_sort(tris.begin(), tris.end(), [](const Tri& a, const Tri& b) { return a.q > b.q; });
  // räumlich gestreut statt nur große Dreiecke: jede zweite Hälfte einmischen
  if (tris.size() > 3000) {
    std::vector<Tri> t2;
    const size_t st = tris.size() / 3000 + 1;
    for (size_t o = 0; o < st; o++) for (size_t i = o; i < tris.size(); i += st) t2.push_back(tris[i]);
    t2.resize(std::min<size_t>(t2.size(), 9000));
    tris.swap(t2);
  }
  struct Sol { PoseD T; int cnt = 0; double rms = 1e30; };
  std::vector<Sol> sols;  // beste unterschiedliche Lagen
  std::mutex mu;
  const Vec3d ctr = bboxOf(src).center().cast<double>();
  const double ext = std::max(1e-3f, bboxOf(src).diag());

  auto verify = [&](PoseD T, Sol& out, std::vector<Vec3f>& x, std::vector<Vec3f>& y, std::vector<int>& usedBy) {
    for (int iter = 0; iter < 3; iter++) {
      const Mat3f R = T.linear().cast<float>();
      const Vec3f t = T.translation().cast<float>();
      x.clear();
      y.clear();
      usedBy.assign(nd, -1);
      double s = 0;
      const float lim = iter == 0 ? 1.5f * tol : tol;
      for (int i = 0; i < ns; i++) {
        const Vec3f q = R * src[i] + t;
        int bj = -1;
        float bd = lim * lim;
        for (int j = 0; j < nd; j++) {
          const float d = (dst[j] - q).squaredNorm();
          if (d < bd && usedBy[j] < 0) { bd = d; bj = j; }
        }
        if (bj >= 0) { usedBy[bj] = i; x.push_back(src[i]); y.push_back(dst[bj]); s += bd; }
      }
      if (x.size() < 3) return false;
      if (iter == 2) { out.T = T; out.cnt = (int)x.size(); out.rms = std::sqrt(s / x.size()); return true; }
      if (!regi::kabsch(x, y, nullptr, T)) return false;
    }
    return false;
  };
  std::atomic<int> bestCnt{0};
  parallelRange(tris.size(), 8, [&](size_t t0, size_t t1) {
    std::vector<Vec3f> x, y, a3(3), b3(3);
    std::vector<int> used;
    std::vector<Sol> loc;
    for (size_t t = t0; t < t1; t++) {
      // vorzeitiger Abbruch, wenn (fast) alle gemeinsamen Marker gefunden sind
      if (bestCnt >= std::max(6, (int)(0.8f * std::min(ns, nd))) && t > 400) break;
      const Tri& q = tris[t];
      const float d01 = ds[(size_t)q.a * ns + q.b], d02 = ds[(size_t)q.a * ns + q.c], d12 = ds[(size_t)q.b * ns + q.c];
      auto lo = std::lower_bound(dp.begin(), dp.end(), d01 - tol, [](const DP& a, float v) { return a.d < v; });
      for (; lo != dp.end() && lo->d <= d01 + tol; ++lo) {
        const float* ri = &dd[(size_t)lo->i * nd];
        const float* rj = &dd[(size_t)lo->j * nd];
        for (int k = 0; k < nd; k++) {
          if (std::fabs(ri[k] - d02) > tol || std::fabs(rj[k] - d12) > tol || k == lo->i || k == lo->j) continue;
          a3[0] = src[q.a]; a3[1] = src[q.b]; a3[2] = src[q.c];
          b3[0] = dst[lo->i]; b3[1] = dst[lo->j]; b3[2] = dst[k];
          PoseD T;
          Sol s;
          if (!regi::kabsch(a3, b3, nullptr, T) || !verify(T, s, x, y, used)) continue;
          if (s.cnt < bestCnt - 1) continue;
          int c = bestCnt;
          while (s.cnt > c && !bestCnt.compare_exchange_weak(c, s.cnt)) {}
          bool dup = false;
          for (auto& l : loc) if (similar(l.T, s.T, ctr, 3 * tol, 6 * tol / ext + 0.02)) {
            if (s.cnt > l.cnt || (s.cnt == l.cnt && s.rms < l.rms)) l = s;
            dup = true;
            break;
          }
          if (!dup) loc.push_back(s);
          if (loc.size() > 64) {
            std::nth_element(loc.begin(), loc.begin() + 16, loc.end(), [](const Sol& a, const Sol& b) { return a.cnt > b.cnt || (a.cnt == b.cnt && a.rms < b.rms); });
            loc.resize(16);
          }
        }
      }
    }
    std::lock_guard<std::mutex> l(mu);
    sols.insert(sols.end(), loc.begin(), loc.end());
  });
  if (sols.empty()) { LOGD("marker", "Keine gemeinsame Marker-Anordnung gefunden"); return res; }
  std::sort(sols.begin(), sols.end(), [](const Sol& a, const Sol& b) { return a.cnt > b.cnt || (a.cnt == b.cnt && a.rms < b.rms); });
  const Sol& b = sols[0];
  // Eindeutigkeit: eine deutlich andere Lage mit gleich vielen Treffern und ähnlicher Abweichung
  bool ambiguous = false;
  for (size_t i = 1; i < sols.size(); i++) {
    if (sols[i].cnt < b.cnt) break;
    if (similar(b.T, sols[i].T, ctr, 4 * tol, 8 * tol / ext + 0.03)) continue;
    if (sols[i].rms < 2.5 * b.rms + 0.15 * tol) ambiguous = true;
  }
  res.T = regi::toFloat(b.T);
  res.fitness = (float)b.cnt / ns;
  res.rmse = (float)b.rms;
  res.ok = !ambiguous && b.cnt >= 3;
  if (ambiguous) LOGW("marker", "Marker-Zuordnung mehrdeutig (%d Treffer) – mehr oder unregelmäßiger verteilte Marker nötig", b.cnt);
  return res;
}
}  // namespace scany
