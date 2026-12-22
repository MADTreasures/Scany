// Delaunay-Triangulierung mit Zwangskanten auf einem ganzzahligen Gitter (exakte Prädikate, daher robust).
#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include "cad/cad_internal.h"

namespace scany::cad {

class Cdt {
 public:
  using V2 = Eigen::Vector2d;
  /// Punkte (müssen paarweise verschieden sein; doppelte Punkte -> TopoError)
  explicit Cdt(const std::vector<V2>& P) {
    V2 lo(1e300, 1e300), hi(-1e300, -1e300);
    for (auto& p : P) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); }
    double ext = std::max((hi - lo).maxCoeff(), 1e-9), sc = (double)(1 << 26) / ext;
    n_ = (int)P.size();
    pt_.resize(n_ + 3);
    for (int i = 0; i < n_; i++) pt_[i] = {std::llround((P[i].x() - lo.x()) * sc), std::llround((P[i].y() - lo.y()) * sc)};
    int64_t M = 1 << 26;
    pt_[n_] = {-4 * M, -3 * M}; pt_[n_ + 1] = {5 * M, -3 * M}; pt_[n_ + 2] = {M / 2, 6 * M};
    t_.push_back({{n_, n_ + 1, n_ + 2}, {-1, -1, -1}, {0, 0, 0}});
    vt_.assign(n_ + 3, 0);
    // Einfügereihenfolge: Schlangenlinie über ein Gitter -> kurze Suchwege
    std::vector<int> ord(n_);
    for (int i = 0; i < n_; i++) ord[i] = i;
    int g = std::max(1, (int)std::sqrt(n_ / 4.0));
    auto cell = [&](int i) { int64_t cy = pt_[i].y * g / (M + 1), cx = pt_[i].x * g / (M + 1); if (cy & 1) cx = g - 1 - cx; return cy * g + cx; };
    std::vector<int64_t> key(n_); for (int i = 0; i < n_; i++) key[i] = cell(i);
    std::sort(ord.begin(), ord.end(), [&](int a, int b) { return key[a] != key[b] ? key[a] < key[b] : (pt_[a].x != pt_[b].x ? pt_[a].x < pt_[b].x : pt_[a].y < pt_[b].y); });
    for (int i : ord) insert(i);
  }
  /// gerichtete Zwangskante; links liegt das Gebiet
  void constrain(int a, int b) {
    if (a == b) return;
    addEdge(a, b);
    if (a < b) net_[key(a, b)]++; else net_[key(b, a)]--;
  }
  /// Dreiecke mit Umlaufzahl 1; andere Werte als 0/1 bedeuten überlappende Konturen -> TopoError
  std::vector<std::array<int, 3>> inside() {
    std::vector<int> w(t_.size(), INT32_MIN), q; int s = vt_[n_];
    q.push_back(s); w[s] = 0;
    for (size_t i = 0; i < q.size(); i++) { int t = q[i]; for (int k = 0; k < 3; k++) {
      int u = t_[t].n[k]; if (u < 0 || w[u] != INT32_MIN) continue;
      int a = t_[t].v[(k + 1) % 3], b = t_[t].v[(k + 2) % 3], d = 0;
      if (t_[t].c[k]) { auto it = net_.find(a < b ? key(a, b) : key(b, a)); if (it != net_.end()) d = a < b ? it->second : -it->second; }
      w[u] = w[t] - d; q.push_back(u); } }     // t liegt links von a->b; auf der Gegenseite fällt die Umlaufzahl um d
    std::vector<std::array<int, 3>> out;
    for (size_t t = 0; t < t_.size(); t++) {
      if (w[t] == 0 || w[t] == INT32_MIN) continue;
      auto& v = t_[t].v;
      if (w[t] != 1 || v[0] >= n_ || v[1] >= n_ || v[2] >= n_) throw TopoError("Konturen überlappen sich");
      out.push_back({v[0], v[1], v[2]});
    }
    return out;
  }

 private:
  struct P { int64_t x, y; };
  struct T { std::array<int, 3> v, n; std::array<uint8_t, 3> c; };
  using I = __int128;
  int n_ = 0; std::vector<P> pt_; std::vector<T> t_; std::vector<int> vt_; int last_ = 0;
  std::unordered_map<uint64_t, int> net_;
  std::vector<std::pair<int, int>> st_;
  static uint64_t key(int a, int b) { return ((uint64_t)(uint32_t)a << 32) | (uint32_t)b; }
  int orient(int a, int b, int c) const {
    I d = (I)(pt_[b].x - pt_[a].x) * (pt_[c].y - pt_[a].y) - (I)(pt_[b].y - pt_[a].y) * (pt_[c].x - pt_[a].x); return d > 0 ? 1 : d < 0 ? -1 : 0; }
  bool inCircle(int a, int b, int c, int d) const {
    I ax = pt_[a].x - pt_[d].x, ay = pt_[a].y - pt_[d].y, bx = pt_[b].x - pt_[d].x, by = pt_[b].y - pt_[d].y, cx = pt_[c].x - pt_[d].x, cy = pt_[c].y - pt_[d].y;
    I r = (ax * ax + ay * ay) * (bx * cy - by * cx) - (bx * bx + by * by) * (ax * cy - ay * cx) + (cx * cx + cy * cy) * (ax * by - ay * bx); return r > 0; }
  int idx(int t, int v) const { for (int k = 0; k < 3; k++) if (t_[t].v[k] == v) return k; return -1; }
  int nidx(int t, int u) const { for (int k = 0; k < 3; k++) if (t_[t].n[k] == u) return k; return -1; }
  void relink(int t, int from, int to) { if (t >= 0) { int k = nidx(t, from); if (k >= 0) t_[t].n[k] = to; } }
  void touch(int t) { for (int k = 0; k < 3; k++) vt_[t_[t].v[k]] = t; }
  /// Diagonale tauschen: Kante gegenüber Ecke i von t
  void flip(int t, int i) {
    int u = t_[t].n[i], j = nidx(u, t);
    T A = t_[t], B = t_[u];
    int p = A.v[i], a = A.v[(i + 1) % 3], b = A.v[(i + 2) % 3], q = B.v[j];
    int nPA = A.n[(i + 2) % 3], nBP = A.n[(i + 1) % 3]; uint8_t cPA = A.c[(i + 2) % 3], cBP = A.c[(i + 1) % 3];   // Kanten p-a, b-p
    int ja = idx(u, a), jb = idx(u, b);
    int nAQ = B.n[jb], nQB = B.n[ja]; uint8_t cAQ = B.c[jb], cQB = B.c[ja];                                        // Kanten a-q, q-b
    t_[t] = {{p, a, q}, {nAQ, u, nPA}, {cAQ, 0, cPA}};
    t_[u] = {{p, q, b}, {nQB, nBP, t}, {cQB, cBP, 0}};
    relink(nAQ, u, t); relink(nBP, t, u);
    touch(t); touch(u);
  }
  void legalize() {
    while (!st_.empty()) {
      auto [t, v] = st_.back(); st_.pop_back();
      int i = idx(t, v); if (i < 0) continue;
      int u = t_[t].n[i]; if (u < 0 || t_[t].c[i]) continue;
      int q = t_[u].v[nidx(u, t)];
      if (!inCircle(t_[t].v[0], t_[t].v[1], t_[t].v[2], q)) continue;
      flip(t, i); st_.push_back({t, v}); st_.push_back({u, v});
    }
  }
  void insert(int p) {
    int t = last_, z = -1;
    for (size_t it = 0;; it++) {
      if (it > t_.size() * 2 + 100) throw TopoError("Punktsuche fehlgeschlagen");
      z = -1; bool moved = false; int zc = 0;
      for (int k0 = 0; k0 < 3; k0++) { int k = (k0 + it) % 3; int o = orient(t_[t].v[(k + 1) % 3], t_[t].v[(k + 2) % 3], p); if (o < 0) { t = t_[t].n[k]; moved = true; break; } if (o == 0) { z = k; zc++; } }
      if (moved) { if (t < 0) throw TopoError("Punkt außerhalb"); continue; }
      if (zc >= 2) throw TopoError("doppelter Punkt");
      break;
    }
    if (z < 0) {
      T A = t_[t]; int b = (int)t_.size(), c = b + 1;
      t_[t] = {{A.v[0], A.v[1], p}, {b, c, A.n[2]}, {0, 0, A.c[2]}};
      t_.push_back({{A.v[1], A.v[2], p}, {c, t, A.n[0]}, {0, 0, A.c[0]}});
      t_.push_back({{A.v[2], A.v[0], p}, {t, b, A.n[1]}, {0, 0, A.c[1]}});
      relink(A.n[0], t, b); relink(A.n[1], t, c);
      touch(t); touch(b); touch(c);
      st_.push_back({t, p}); st_.push_back({b, p}); st_.push_back({c, p});
    } else {
      int u = t_[t].n[z]; T A = t_[t];
      int o = A.v[z], a = A.v[(z + 1) % 3], b = A.v[(z + 2) % 3], nOA = A.n[(z + 2) % 3], nBO = A.n[(z + 1) % 3]; uint8_t cOA = A.c[(z + 2) % 3], cBO = A.c[(z + 1) % 3], cz = A.c[z];
      if (u < 0) throw TopoError("Punkt auf Hülle");
      T B = t_[u]; int j = nidx(u, t), q = B.v[j], ja = idx(u, a), jb = idx(u, b);
      int nAQ = B.n[jb], nQB = B.n[ja]; uint8_t cAQ = B.c[jb], cQB = B.c[ja];
      int t2 = (int)t_.size(), u2 = t2 + 1;
      t_[t] = {{o, a, p}, {u, t2, nOA}, {cz, 0, cOA}};
      t_.push_back({{o, p, b}, {u2, nBO, t}, {cz, cBO, 0}});
      t_[u] = {{q, p, a}, {t, nAQ, u2}, {cz, cAQ, 0}};
      t_.push_back({{q, b, p}, {t2, u, nQB}, {cz, 0, cQB}});
      relink(nBO, t, t2); relink(nQB, u, u2);
      touch(t); touch(t2); touch(u); touch(u2);
      for (int x : {t, t2, u, u2}) st_.push_back({x, p});
    }
    last_ = t; legalize();
  }
  /// Dreieck mit gerichteter Kante a->b (Ecke k gegenüber) suchen
  bool findEdge(int a, int b, int& t, int& k) const {
    int s = vt_[a]; t = s;
    do { int i = idx(t, a); if (t_[t].v[(i + 1) % 3] == b) { k = (i + 2) % 3; return true; } t = t_[t].n[(i + 1) % 3]; } while (t >= 0 && t != s);
    if (t < 0) { t = s; do { int i = idx(t, a); if (t_[t].v[(i + 1) % 3] == b) { k = (i + 2) % 3; return true; } t = t_[t].n[(i + 2) % 3]; } while (t >= 0 && t != s); }
    return false;
  }
  void mark(int t, int k) { t_[t].c[k] = 1; int u = t_[t].n[k]; if (u >= 0) t_[u].c[nidx(u, t)] = 1; }
  void addEdge(int a, int b) {
    int t, k;
    if (findEdge(a, b, t, k)) { mark(t, k); return; }
    std::vector<std::pair<int, int>> cross, fresh;
    // Startdreieck an a
    int s = vt_[a]; t = s; bool ok = false; int r = -1, l = -1;
    do {
      int i = idx(t, a), x = t_[t].v[(i + 1) % 3], y = t_[t].v[(i + 2) % 3];
      int ox = orient(a, b, x), oy = orient(a, b, y);
      if (ox < 0 && oy > 0) { ok = true; r = x; l = y; if (t_[t].c[i]) throw TopoError("Konturen schneiden sich"); break; }
      if (ox == 0 && oy > 0) { I d = (I)(pt_[b].x - pt_[a].x) * (pt_[x].x - pt_[a].x) + (I)(pt_[b].y - pt_[a].y) * (pt_[x].y - pt_[a].y); if (d > 0) throw TopoError("Punkt liegt auf einer Kontur"); }
      t = t_[t].n[(i + 1) % 3];
    } while (t >= 0 && t != s);
    if (!ok) throw TopoError("Kante nicht einfügbar");
    cross.push_back({r, l});
    while (true) {
      int kk; int i = idx(t, r), j = idx(t, l); kk = 3 - i - j; int u = t_[t].n[kk]; int q = t_[u].v[nidx(u, t)];
      if (q == b) break;
      int o = orient(a, b, q);
      if (o == 0) throw TopoError("Punkt liegt auf einer Kontur");
      if (o < 0) r = q; else l = q;
      t = u; int m = 3 - idx(t, r) - idx(t, l);
      if (t_[t].c[m]) throw TopoError("Konturen schneiden sich");
      cross.push_back({r, l});
    }
    size_t guard = 0, lim = 200 + cross.size() * cross.size() * 4;
    for (size_t h = 0; h < cross.size(); h++) {
      if (++guard > lim) throw TopoError("Kante nicht einfügbar");
      auto [x, y] = cross[h];
      if (!findEdge(x, y, t, k)) continue;
      int u = t_[t].n[k], p = t_[t].v[k], q = t_[u].v[nidx(u, t)];
      if (orient(p, x, q) <= 0 || orient(p, q, y) <= 0) { cross.push_back({x, y}); continue; }
      flip(t, k);
      if (p != a && p != b && q != a && q != b && orient(a, b, p) * orient(a, b, q) < 0) cross.push_back({p, q}); else fresh.push_back({p, q});
    }
    if (!findEdge(a, b, t, k)) throw TopoError("Kante nicht einfügbar");
    mark(t, k);
    for (int pass = 0; pass < 30; pass++) {
      bool sw = false;
      for (auto& e : fresh) {
        if ((e.first == a && e.second == b) || (e.first == b && e.second == a)) continue;
        if (!findEdge(e.first, e.second, t, k) || t_[t].c[k]) continue;
        int u = t_[t].n[k]; if (u < 0) continue;
        int p = t_[t].v[k], q = t_[u].v[nidx(u, t)];
        if (!inCircle(t_[t].v[0], t_[t].v[1], t_[t].v[2], q) || orient(p, e.first, q) <= 0 || orient(p, q, e.second) <= 0) continue;
        flip(t, k); e = {p, q}; sw = true;
      }
      if (!sw) break;
    }
  }
};
}  // namespace scany::cad
