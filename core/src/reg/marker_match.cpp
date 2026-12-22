#include "reg/marker_match.h"

#include <algorithm>
#include <cmath>
namespace scany {
MarkerMatch matchMarkers(const std::vector<Vec3f>& S, const std::vector<Vec3f>& D, float tol) {
  MarkerMatch best;
  const int n = (int)std::min<size_t>(S.size(), 80), m = (int)std::min<size_t>(D.size(), 80);
  if (n < 3 || m < 3) return best;
  struct Pair { float d; int a, b; };
  std::vector<Pair> pd;
  for (int a = 0; a < m; a++) for (int b = 0; b < m; b++) if (a != b) { float d = (D[a] - D[b]).norm(); if (d > 6 * tol) pd.push_back({d, a, b}); }
  std::sort(pd.begin(), pd.end(), [](auto& x, auto& y) { return x.d < y.d; });
  struct Cand { Pose T; int common; float rmse; };
  std::vector<Cand> cs;
  long budget = 4000000;
  auto evaluate = [&](Pose T) {
    std::vector<Vec3f> s, d; float e = 0;
    for (int it = 0; it < 3; it++) {
      s.clear(); d.clear(); e = 0;
      std::vector<char> used(m, 0);
      for (int i = 0; i < n; i++) {
        Vec3f q = T * S[i]; int bi = -1; float bd = tol * tol * (it ? 1 : 4);
        for (int k = 0; k < m; k++) if (!used[k]) { float x = (q - D[k]).squaredNorm(); if (x < bd) { bd = x; bi = k; } }
        if (bi >= 0) { used[bi] = 1; s.push_back(S[i]); d.push_back(D[bi]); e += bd; }
      }
      if (s.size() < 3) return;
      RegResult r = registerPoints(s, d);
      if (!r.ok) return;
      T = r.T;
    }
    cs.push_back({T, (int)s.size(), std::sqrt(e / s.size())});
  };
  for (int a = 0; a < n && budget > 0; a++) for (int b = a + 1; b < n && budget > 0; b++) {
    float dab = (S[a] - S[b]).norm();
    if (dab < 6 * tol) continue;
    for (int c = b + 1; c < n && budget > 0; c++) {
      float dac = (S[a] - S[c]).norm(), dbc = (S[b] - S[c]).norm();
      if (dac < 6 * tol || dbc < 6 * tol || (S[b] - S[a]).cross(S[c] - S[a]).norm() < 0.1f * dab * dac) continue;   // fast auf einer Linie
      auto lo = std::lower_bound(pd.begin(), pd.end(), dab - tol, [](const Pair& p, float v) { return p.d < v; });
      for (; lo != pd.end() && lo->d <= dab + tol; ++lo) for (int k = 0; k < m; k++) {
        budget--;
        if (k == lo->a || k == lo->b || std::fabs((D[lo->a] - D[k]).norm() - dac) > tol || std::fabs((D[lo->b] - D[k]).norm() - dbc) > tol) continue;
        RegResult r = registerPoints({S[a], S[b], S[c]}, {D[lo->a], D[lo->b], D[k]});
        if (r.ok && (r.T * S[a] - D[lo->a]).norm() < tol) evaluate(r.T);
      }
    }
    // sobald eine Lage die Mehrheit der Marker erklärt, ist weitere Suche unnötig
    for (auto& q : cs) if (q.common >= std::max(5, (int)(0.7f * std::min(n, m)))) budget = 0;
  }
  if (cs.empty()) return best;
  std::sort(cs.begin(), cs.end(), [](auto& x, auto& y) { return x.common != y.common ? x.common > y.common : x.rmse < y.rmse; });
  best.ok = true; best.T = cs[0].T; best.common = cs[0].common; best.rmse = cs[0].rmse; best.fitness = (float)cs[0].common / std::min(n, m);
  for (auto& q : cs) if (q.common == cs[0].common && ((q.T.linear() - cs[0].T.linear()).norm() > 0.1f || (q.T.translation() - cs[0].T.translation()).norm() > 10 * tol)) { best.ambiguous = true; break; }
  return best;
}
}  // namespace scany
