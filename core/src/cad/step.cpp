// STEP-Ausgabe (ISO 10303-21, AP214): analytische Flächen mit gemeinsamer Topologie, Rest als ebene Facetten.
#include <Eigen/Dense>
#include <algorithm>
#include <cstdio>
#include <ctime>
#include <queue>
#include <unordered_map>
#include "base/log.h"
#include "cad/cad_internal.h"

namespace scany::cad {
namespace {
struct RegionFail { int id; std::string why; };

/// Freiformbereich durch Halbkantenkollaps (Quadrikfehler) auf höchstens target Dreiecke bringen; Ränder bleiben fest.
void reduceFree(Mesh& m, std::vector<int>& lab, size_t target) {
  size_t nf = m.F.size(), cnt = 0; for (int l : lab) cnt += l < 0;
  if (cnt <= target) return;
  Topo t = buildTopo(m); std::vector<uint8_t> lock(m.V.size(), 0), dead(nf, 0);
  for (size_t f = 0; f < nf; f++) for (int k = 0; k < 3; k++) if (lab[f] >= 0 || t.ff[f][k] < 0) { lock[m.F[f][k]] = 1; if (lab[f] < 0) lock[m.F[f][(k + 1) % 3]] = 1; }
  using M4 = Eigen::Matrix4d; std::vector<M4> Q(m.V.size(), M4::Zero()); std::vector<std::vector<int>> vf(m.V.size());
  auto P = [&](int v) { return Vec3d(m.V[v].cast<double>()); };
  for (size_t f = 0; f < nf; f++) { if (lab[f] >= 0) continue; const Vec3i& F = m.F[f]; Vec3d n = (P(F[1]) - P(F[0])).cross(P(F[2]) - P(F[0])); double a = n.norm(); if (a > 0) n /= a; Eigen::Vector4d p(n.x(), n.y(), n.z(), -n.dot(P(F[0]))); for (int k = 0; k < 3; k++) { Q[F[k]] += a * p * p.transpose(); vf[F[k]].push_back((int)f); } }
  struct E { double c; int v, u, s; bool operator<(const E& o) const { return c > o.c; } };
  std::priority_queue<E> pq; std::vector<int> ver(m.V.size(), 0);
  auto push = [&](int v) { if (lock[v]) return; E b{1e300, v, -1, ver[v]}; for (int f : vf[v]) if (!dead[f]) for (int k = 0; k < 3; k++) { int u = m.F[f][k]; if (u == v) continue; Eigen::Vector4d x; x << P(u), 1; double c = x.dot((Q[v] + Q[u]) * x) + 1e-9 * (P(u) - P(v)).squaredNorm(); if (c < b.c) { b.c = c; b.u = u; } } if (b.u >= 0) pq.push(b); };
  auto ok = [&](int v, int u) { std::set<int> a, b; int sh = 0; for (int f : vf[v]) if (!dead[f]) { const Vec3i& F = m.F[f]; bool has = F[0] == u || F[1] == u || F[2] == u; sh += has; for (int k = 0; k < 3; k++) if (F[k] != v) a.insert(F[k]); if (has) continue; Vec3d q[3], r[3]; for (int k = 0; k < 3; k++) { q[k] = P(F[k]); r[k] = F[k] == v ? P(u) : q[k]; } Vec3d n0 = (q[1] - q[0]).cross(q[2] - q[0]), n1 = (r[1] - r[0]).cross(r[2] - r[0]); double e = std::max({(r[1] - r[0]).squaredNorm(), (r[2] - r[1]).squaredNorm(), (r[0] - r[2]).squaredNorm()}); if (n1.norm() < 0.02 * e || n0.dot(n1) < 0.3 * n0.norm() * n1.norm()) return false; }
    for (int q = t.off[u]; q < t.off[u + 1]; q++) if (lab[t.vf[q]] >= 0) for (int k = 0; k < 3; k++) b.insert(m.F[t.vf[q]][k]);
    for (int f : vf[u]) if (!dead[f]) for (int k = 0; k < 3; k++) b.insert(m.F[f][k]); int c = 0; for (int x : a) if (x != u && b.count(x)) c++; return sh == 2 && c == 2; };
  for (size_t v = 0; v < m.V.size(); v++) if (!vf[v].empty()) push((int)v);
  while (cnt > target && !pq.empty()) {
    E e = pq.top(); pq.pop(); if (e.s != ver[e.v] || lock[e.v]) continue;
    int u = e.u; if (!ok(e.v, u)) { u = -1; std::vector<std::pair<double, int>> alt; for (int f : vf[e.v]) if (!dead[f]) for (int k = 0; k < 3; k++) { int w = m.F[f][k]; if (w == e.v || w == e.u) continue; Eigen::Vector4d x; x << P(w), 1; alt.push_back({x.dot((Q[e.v] + Q[w]) * x), w}); } std::sort(alt.begin(), alt.end()); for (auto& [c, w] : alt) if (ok(e.v, w)) { u = w; break; } if (u < 0) continue; }
    for (int f : vf[e.v]) { if (dead[f]) continue; Vec3i& F = m.F[f]; if (F[0] == u || F[1] == u || F[2] == u) { dead[f] = 1; cnt--; continue; } for (int k = 0; k < 3; k++) if (F[k] == e.v) F[k] = u; vf[u].push_back(f); }
    vf[e.v].clear(); Q[u] += Q[e.v]; ver[e.v]++;
    std::vector<int>& l = vf[u]; l.erase(std::remove_if(l.begin(), l.end(), [&](int f) { return dead[f]; }), l.end());
    std::set<int> nb{u}; for (int f : l) for (int k = 0; k < 3; k++) nb.insert(m.F[f][k]); for (int v : nb) { ver[v]++; push(v); }
  }
  size_t w = 0; for (size_t f = 0; f < nf; f++) if (!dead[f]) { m.F[w] = m.F[f]; lab[w] = lab[f]; w++; } m.F.resize(w); lab.resize(w); m.tag = lab;
}

struct Writer {
  std::string b; int id = 0;
  static std::string num(double v) { if (std::fabs(v) < 1e-14) v = 0; char s[40]; snprintf(s, sizeof s, "%.12G", v); std::string r = s; for (auto& c : r) if (c == ',') c = '.'; size_t e = r.find('E'); std::string m = r.substr(0, e), x = e == std::string::npos ? "" : r.substr(e); if (m.find('.') == std::string::npos) m += '.'; return m + x; }
  int put(const std::string& s) { ++id; b += '#'; b += std::to_string(id); b += '='; b += s; b += ";\n"; return id; }
  static std::string r(int i) { return "#" + std::to_string(i); }
  static std::string list(const std::vector<int>& v) { std::string s = "("; for (size_t i = 0; i < v.size(); i++) { if (i) s += ','; s += r(v[i]); } return s + ")"; }
  int point(const Vec3d& p) { return put("CARTESIAN_POINT(''," "(" + num(p.x()) + "," + num(p.y()) + "," + num(p.z()) + "))"); }
  int dir(const Vec3d& p) { return put("DIRECTION(''," "(" + num(p.x()) + "," + num(p.y()) + "," + num(p.z()) + "))"); }
  int place(const Vec3d& p, const Vec3d& z, const Vec3d& x) { int a = point(p), c = dir(z), d = dir(x); return put("AXIS2_PLACEMENT_3D(''," + r(a) + "," + r(c) + "," + r(d) + ")"); }
};
std::string stepString(const std::string& s) {      // UTF-8 -> ISO 10303-21
  std::string o; for (size_t i = 0; i < s.size();) { unsigned char c = s[i]; if (c == '\'') { o += "''"; i++; } else if (c == '\\') { o += "\\\\"; i++; } else if (c < 128) { if (c >= 32) o += (char)c; i++; }
    else { int n = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : 1; uint32_t u = c & (0x3F >> n); i++; while (n-- && i < s.size()) u = (u << 6) | (s[i++] & 0x3F); char t[32]; if (u > 0xFFFF) snprintf(t, sizeof t, "\\X4\\%08X\\X0\\", u); else snprintf(t, sizeof t, "\\X2\\%04X\\X0\\", u); o += t; } }
  return o; }

struct OE { int e; bool fwd; };       // gerichtete Kante
struct Exporter {
  const Part& part; Mesh m; std::vector<int> lab; Topo t; std::map<int, Surf> surf; Writer w; StepReport rep;
  std::vector<Chain> ch; std::vector<Vec3d> X; std::unordered_map<int, int> vp; std::unordered_map<uint64_t, int> le;  // Eckpunkt- und Linienkanten-Cache
  std::unordered_map<int, Vec3d> extra; int nextExtra = -10;
  struct EdgeInfo { int v0, v1; }; std::unordered_map<int, EdgeInfo> ei;
  std::vector<std::vector<OE>> ce;                            // Kanten je Kette, in Laufrichtung (a links)
  std::vector<int> comp; std::vector<std::vector<int>> shellFaces;
  Exporter(const Part& p) : part(p) {}

  Vec3d pos(int v) { return v >= 0 ? X[v] : extra.at(v); }
  int vertex(int v) { auto it = vp.find(v); if (it != vp.end()) return it->second; int p = w.point(pos(v)); return vp[v] = w.put("VERTEX_POINT(''," + Writer::r(p) + ")"); }
  int mkEdge(int a, int b, int curve) { int va = vertex(a), vb = vertex(b); int e = w.put("EDGE_CURVE(''," + Writer::r(va) + "," + Writer::r(vb) + "," + Writer::r(curve) + ",.T.)"); ei[e] = {a, b}; return e; }
  int lineEdge(int a, int b) { Vec3d p = pos(a), d = pos(b) - p; double l = d.norm(); if (l < 1e-12) d = Vec3d::UnitX(); else d /= l; int o = w.point(p), q = w.dir(d), v = w.put("VECTOR(''," + Writer::r(q) + ",1.)"); return mkEdge(a, b, w.put("LINE(''," + Writer::r(o) + "," + Writer::r(v) + ")")); }
  OE facetEdge(int a, int b) { uint64_t k = ((uint64_t)(uint32_t)std::min(a, b) << 32) | (uint32_t)std::max(a, b); auto it = le.find(k); if (it == le.end()) it = le.emplace(k, lineEdge(std::min(a, b), std::max(a, b))).first; return {it->second, a < b}; }
  int circleEdge(int a, int b, const Vec3d& c, const Vec3d& n, double r) { Vec3d x = pos(a) - c; x -= n * n.dot(x); x.normalize(); int p = w.place(c, n, x); return mkEdge(a, b, w.put("CIRCLE(''," + Writer::r(p) + "," + Writer::num(r) + ")")); }
  /// kubische interpolierende B-Spline-Kurve mit exakten Endtangenten
  int splineEdge(const std::vector<Vec3d>& x, int a, int b, Vec3d t0, Vec3d t1) {
    int n = (int)x.size(); if (n == 2 && (t0.cross(t1).norm() < 1e-9)) return lineEdge(a, b);
    std::vector<double> u(n, 0); for (int i = 1; i < n; i++) u[i] = u[i - 1] + std::max(1e-9, (x[i] - x[i - 1]).norm());
    if (t0.dot(x[1] - x[0]) < 0) t0 = -t0; if (t1.dot(x[n - 1] - x[n - 2]) < 0) t1 = -t1;
    std::vector<double> kn(4, u[0]); for (int i = 1; i + 1 < n; i++) kn.push_back(u[i]); for (int i = 0; i < 4; i++) kn.push_back(u[n - 1]);
    std::vector<Vec3d> P(n + 2); P[0] = x[0]; P[1] = x[0] + t0 * (u[1] - u[0]) / 3; P[n + 1] = x[n - 1]; P[n] = x[n - 1] - t1 * (u[n - 1] - u[n - 2]) / 3;
    int q = n - 2; if (q > 0) { std::vector<double> A(q), B(q), C(q); std::vector<Vec3d> R(q);
      for (int i = 1; i + 1 < n; i++) { int s = i + 3; double tt = u[i], N[4] = {1, 0, 0, 0}, L[4], Rr[4]; for (int j = 1; j <= 3; j++) { L[j] = tt - kn[s + 1 - j]; Rr[j] = kn[s + j] - tt; double sv = 0; for (int r = 0; r < j; r++) { double tm = N[r] / (Rr[r + 1] + L[j - r]); N[r] = sv + Rr[r + 1] * tm; sv = L[j - r] * tm; } N[j] = sv; }
        A[i - 1] = N[0]; B[i - 1] = N[1]; C[i - 1] = N[2]; R[i - 1] = x[i]; }
      R[0] -= A[0] * P[1]; R[q - 1] -= C[q - 1] * P[n]; for (int i = 1; i < q; i++) { double f = A[i] / B[i - 1]; B[i] -= f * C[i - 1]; R[i] -= f * R[i - 1]; } P[q + 1] = R[q - 1] / B[q - 1]; for (int i = q - 2; i >= 0; i--) P[i + 2] = (R[i] - C[i] * P[i + 3]) / B[i]; }
    std::vector<int> cp; for (auto& p : P) cp.push_back(w.point(p)); std::string mu = "(4", ks = "(" + Writer::num(u[0]); for (int i = 1; i + 1 < n; i++) { mu += ",1"; ks += "," + Writer::num(u[i]); } mu += ",4)"; ks += "," + Writer::num(u[n - 1]) + ")";
    return mkEdge(a, b, w.put("B_SPLINE_CURVE_WITH_KNOTS('',3," + Writer::list(cp) + ",.UNSPECIFIED.,.F.,.F.," + mu + "," + ks + ",.UNSPECIFIED.)")); }

  void face(const std::vector<std::vector<OE>>& loops, int surface, bool same, int shell) {
    std::vector<int> bs; for (size_t i = 0; i < loops.size(); i++) {
      std::vector<int> oe; int prev = -1, first = -1; for (auto& e : loops[i]) { const EdgeInfo& q = ei[e.e]; int s = e.fwd ? q.v0 : q.v1, d = e.fwd ? q.v1 : q.v0; if (first < 0 && oe.empty()) first = s; else if (s != prev) throw TopoError("Kantenzug nicht geschlossen"); prev = d; oe.push_back(w.put("ORIENTED_EDGE('',*,*," + Writer::r(e.e) + (e.fwd ? ",.T.)" : ",.F.)"))); }
      if (oe.empty() || prev != first) throw TopoError("Kantenzug nicht geschlossen");
      int l = w.put("EDGE_LOOP(''," + Writer::list(oe) + ")"); bs.push_back(w.put(std::string(i ? "FACE_BOUND" : "FACE_OUTER_BOUND") + "(''," + Writer::r(l) + ",.T.)")); }
    shellFaces[shell].push_back(w.put("ADVANCED_FACE(''," + Writer::list(bs) + "," + Writer::r(surface) + (same ? ",.T.)" : ",.F.)"))); }

  // ---- Vorbereitung ----
  void prepare() {
    t = buildTopo(m); ch = traceChains(m, t, lab); X.resize(m.V.size()); for (size_t i = 0; i < X.size(); i++) X[i] = m.V[i].cast<double>();
    // Randpunkte in voller Genauigkeit auf die Flächen setzen
    std::unordered_map<int, std::set<int>> at; for (auto& c : ch) for (int v : c.v) { if (c.a >= 0) at[v].insert(c.a); if (c.b >= 0) at[v].insert(c.b); }
    for (auto& [v, s] : at) { std::vector<Surf> l; for (int i : s) l.push_back(surf.at(i)); Vec3d x = X[v]; if (solvePoint(l, x) < 1e-5 && (x - X[v]).norm() < 1e-3) X[v] = x; }
    comp.assign(m.F.size(), -1); std::vector<int> st; int n = 0; for (size_t f = 0; f < m.F.size(); f++) if (comp[f] < 0) { comp[f] = n; st.assign(1, (int)f); for (size_t i = 0; i < st.size(); i++) for (int k = 0; k < 3; k++) { int g = t.ff[st[i]][k]; if (g >= 0 && comp[g] < 0) { comp[g] = n; st.push_back(g); } } n++; } shellFaces.assign(n, {});
  }
  std::vector<std::set<int>> split;       // je Kette: Eckpunkte, an denen geteilt wird
  struct Reg { int id, shell; std::vector<int> faces; std::vector<std::vector<std::pair<int, bool>>> loops; double th0 = 0; std::vector<std::array<int, 2>> sv; std::vector<int> wind; int bot = -1, top = -1; Surf s; bool full = false; };
  std::vector<Reg> regs;

  std::vector<int> loopVerts(const Reg& r, size_t l) { std::vector<int> v; for (auto& [c, rev] : r.loops[l]) { size_t n = ch[c].v.size(); for (size_t i = 0; i + (ch[c].closed ? 0 : 1) < n; i++) v.push_back(ch[c].v[rev ? n - 1 - i : i]); } return v; }
  double ang(const Surf& s, const Vec3d& x) { Vec3d e1, e2; frameOf(s.n, e1, e2); Vec3d d = x - s.p; return std::atan2(d.dot(e2), d.dot(e1)); }

  void collect() {
    std::vector<int> rc(m.F.size(), -1), st; regs.clear();
    for (size_t f = 0; f < m.F.size(); f++) if (lab[f] >= 0 && rc[f] < 0) { Reg r; r.id = lab[f]; r.shell = comp[f]; r.s = surf.at(r.id); rc[f] = (int)regs.size(); st.assign(1, (int)f); for (size_t i = 0; i < st.size(); i++) for (int k = 0; k < 3; k++) { int g = t.ff[st[i]][k]; if (g >= 0 && rc[g] < 0 && lab[g] == lab[f]) { rc[g] = rc[f]; st.push_back(g); } } r.faces = st; regs.push_back(r); }
    std::vector<std::vector<std::pair<int, bool>>> rch(regs.size());
    for (size_t i = 0; i < ch.size(); i++) { if (ch[i].fa >= 0 && rc[ch[i].fa] >= 0) rch[rc[ch[i].fa]].push_back({(int)i, false}); if (ch[i].fb >= 0 && rc[ch[i].fb] >= 0) rch[rc[ch[i].fb]].push_back({(int)i, true}); }
    split.assign(ch.size(), {});
    for (size_t q = 0; q < regs.size(); q++) { Reg& r = regs[q]; std::vector<uint8_t> used(rch[q].size(), 0);
      auto S = [&](size_t i) { auto& c = ch[rch[q][i].first]; return rch[q][i].second ? c.v.back() : c.v.front(); }; auto E = [&](size_t i) { auto& c = ch[rch[q][i].first]; return rch[q][i].second ? c.v.front() : c.v.back(); };
      for (size_t i = 0; i < used.size(); i++) if (!used[i]) { used[i] = 1; r.loops.push_back({rch[q][i]}); if (ch[rch[q][i].first].closed) continue; int s = S(i), e = E(i); while (e != s) { size_t j = 0; for (; j < used.size(); j++) if (!used[j] && !ch[rch[q][j].first].closed && S(j) == e) break; if (j == used.size()) throw RegionFail{r.id, "Kontur offen"}; used[j] = 1; r.loops.back().push_back(rch[q][j]); e = E(j); } }
      revolve(r); }
    for (size_t i = 0; i < ch.size(); i++) if (ch[i].closed && split[i].size() < 2) { split[i].insert(ch[i].v[0]); split[i].insert(ch[i].v[ch[i].v.size() / 2]); }
  }
  /// Umlaufende Flächen: Ränder und Teilungswinkel bestimmen
  void revolve(Reg& r) {
    if (r.s.k == SK::Plane) return;
    if (r.s.k == SK::Sphere) {
      if (r.loops.empty()) { r.full = true; return; }
      if (r.loops.size() == 1) {      // Kappe: Achse durch die Mitte des Randkreises
        auto v = loopVerts(r, 0); Vec3d a = Vec3d::Zero(); for (size_t i = 0; i < v.size(); i++) a += (X[v[i]] - r.s.p).cross(X[v[(i + 1) % v.size()]] - r.s.p); a.normalize(); if (r.s.concave) a = -a;      // a zeigt zur Kappenspitze
        double mx = -1, mn = 1; for (int x : v) { double c = (X[x] - r.s.p).dot(a) / r.s.r; mx = std::max(mx, c); mn = std::min(mn, c); }
        r.s.n = a; if (mn > std::cos(rad(80))) return;            // flache Kappe: ohne Pol darstellbar
        if (mx - mn > 1e-5) throw RegionFail{r.id, "Kugelrand nicht kreisförmig"};
        r.full = true; r.top = r.bot = -1; r.wind = {1}; }
      else { Vec3d c = Vec3d::Zero(); for (int f : r.faces) c += (X[m.F[f][0]] - r.s.p); if (c.norm() < 1e-9) throw RegionFail{r.id, "Kugelzone"}; c.normalize(); r.s.n = c; for (int f : r.faces) for (int k = 0; k < 3; k++) if ((X[m.F[f][k]] - r.s.p).dot(c) < std::cos(rad(80)) * r.s.r) throw RegionFail{r.id, "Kugelzone"}; return; }
    } else {
      double sg = r.s.concave ? -1 : 1; std::vector<std::pair<double, double>> hole; int nb = 0, nt = 0;
      for (size_t l = 0; l < r.loops.size(); l++) { auto v = loopVerts(r, l); double a0 = sg * ang(r.s, X[v[0]]), a = a0, lo = a0, hi = a0; for (size_t i = 1; i <= v.size(); i++) { a += std::remainder(sg * ang(r.s, X[v[i % v.size()]]) - a, 2 * kPi); lo = std::min(lo, a); hi = std::max(hi, a); } int wn = (int)std::lround((a - a0) / (2 * kPi)); r.wind.push_back(wn); if (wn == 1) { r.bot = (int)l; nb++; } else if (wn == -1) { r.top = (int)l; nt++; } else if (wn) throw RegionFail{r.id, "Kontur ungültig"}; else hole.push_back({0.5 * (lo + hi), 0.5 * (hi - lo)}); }
      if (!nb && !nt) { for (auto& h : hole) if (h.second > kPi * 0.995) throw RegionFail{r.id, "Mantelfläche überlappt"}; return; }
      if (nb > 1 || nt != 1 || (!nb && r.s.k != SK::Cone)) throw RegionFail{r.id, "mehrere Ränder"};
      r.full = true; double bc = -1e9; for (int i = 0; i < 24; i++) { double u = i * kPi / 24, c = 1e9; for (auto& h : hole) for (int k = 0; k < 2; k++) c = std::min(c, std::fabs(std::remainder(u + k * kPi - h.first, 2 * kPi)) - h.second); if (c > bc + 1e-6) { bc = c; r.th0 = u; } if (hole.empty()) break; }
      if (bc < 0.02) throw RegionFail{r.id, "Öffnungen lassen keine Teilung zu"}; }
    // Teilungspunkte auf den Rändern
    for (size_t l = 0; l < r.loops.size(); l++) { r.sv.push_back({-1, -1}); if (r.wind[l] == 0) continue; double sg = r.s.concave ? -1 : 1;
      for (int k = 0; k < 2; k++) { double best = 1e9; int bv = -1, bcn = -1; for (auto& [c, rev] : r.loops[l]) for (int v : ch[c].v) { double d = std::fabs(std::remainder(sg * ang(r.s, X[v]) - r.th0 - k * kPi, 2 * kPi)); if (d < best) { best = d; bv = v; bcn = c; } } r.sv.back()[k] = bv; if (ch[bcn].closed || (bv != ch[bcn].v.front() && bv != ch[bcn].v.back())) split[bcn].insert(bv); } }
  }
  // ---- Kanten ----
  void edges() {
    ce.assign(ch.size(), {});
    for (size_t i = 0; i < ch.size(); i++) {
      Chain& c = ch[i]; if (c.a < 0) continue; const Surf A = surf.at(c.a);
      if (c.b == kFree) { size_t n = c.v.size(); for (size_t k = 0; k + (c.closed ? 0 : 1) < n; k++) ce[i].push_back(facetEdge(c.v[k], c.v[(k + 1) % n])); continue; }
      // geschlossene Kette am ersten Teilungspunkt beginnen
      std::vector<int> v = c.v; if (c.closed) { size_t s = 0; while (!split[i].count(v[s])) s++; std::rotate(v.begin(), v.begin() + s, v.end()); v.push_back(v[0]); }
      Vec3d cc, cn; double cr = 0; bool circ = c.b >= 0 && circleOf(A, surf.at(c.b), X[v[v.size() / 2]], cc, cn, cr);
      if (c.b == kBorder && A.k != SK::Plane && v.size() > 8) {   // offener Rand als Kreis, wenn er senkrecht zur Achse liegt
        double lo = 1e300, hi = -1e300; Vec3d mid = Vec3d::Zero(); for (int x : v) { double s = (X[x] - A.p).dot(A.n); lo = std::min(lo, s); hi = std::max(hi, s); }
        if (hi - lo < 2e-5 && A.k != SK::Sphere) { double s = 0.5 * (lo + hi); circ = true; cc = A.p + A.n * s; cn = A.n; cr = A.k == SK::Cone ? A.r + s * std::tan(A.al) : A.r; for (int x : v) X[x] += A.n * (s - (X[x] - A.p).dot(A.n)); } (void)mid; }
      if (circ) for (int x : v) { Vec3d d = X[x] - cc; if (std::fabs(d.dot(cn)) > 5e-5 || std::fabs((d - cn * d.dot(cn)).norm() - cr) > 5e-5) circ = false; }
      size_t s = 0; for (size_t k = 1; k < v.size(); k++) {
        if (k + 1 < v.size() && !split[i].count(v[k])) continue;
        std::vector<Vec3d> x; for (size_t q = s; q <= k; q++) x.push_back(X[v[q]]);
        int a = v[s], b = v[k]; double dev = 0; Vec3d d = x.back() - x.front(); double L = d.norm(); if (L > 1e-9) d /= L; for (auto& p : x) { Vec3d q = p - x[0]; dev = std::max(dev, (q - d * q.dot(d)).norm()); }
        if (circ) { Vec3d n = cn; double sw = 0; for (size_t q = 1; q < x.size(); q++) sw += (x[q - 1] - cc).cross(x[q] - cc).dot(n); if (sw < 0) n = -n; ce[i].push_back({circleEdge(a, b, cc, n, cr), true}); }
        else if (L > 1e-9 && dev < 1e-5) ce[i].push_back({lineEdge(a, b), true});
        else if (c.b == kBorder && A.k == SK::Plane) for (size_t q = s; q < k; q++) ce[i].push_back(facetEdge(v[q], v[q + 1]));
        else { Vec3d t0 = x[1] - x[0], t1 = x.back() - x[x.size() - 2]; if (c.b >= 0) { const Surf& B = surf.at(c.b); Vec3d g0 = A.grad(x[0]).cross(B.grad(x[0])), g1 = A.grad(x.back()).cross(B.grad(x.back())); if (g0.norm() > 1e-3) t0 = g0; if (g1.norm() > 1e-3) t1 = g1; } ce[i].push_back({splineEdge(x, a, b, t0.normalized(), t1.normalized()), true}); }
        s = k; }
    }
  }
  std::vector<OE> loopEdges(const Reg& r, size_t l) { std::vector<OE> o; for (auto& [c, rev] : r.loops[l]) { if (!rev) o.insert(o.end(), ce[c].begin(), ce[c].end()); else for (auto it = ce[c].rbegin(); it != ce[c].rend(); ++it) o.push_back({it->e, !it->fwd}); } return o; }
  int startOf(const OE& e) { return e.fwd ? ei[e.e].v0 : ei[e.e].v1; }
  std::vector<OE> between(const std::vector<OE>& l, int a, int b, int reg) { size_t s = 0; while (s < l.size() && startOf(l[s]) != a) s++; if (s == l.size()) throw RegionFail{reg, "Teilungspunkt fehlt"}; std::vector<OE> o; for (size_t i = 0; i < l.size(); i++) { const OE& e = l[(s + i) % l.size()]; o.push_back(e); if ((e.fwd ? ei[e.e].v1 : ei[e.e].v0) == b) return o; } throw RegionFail{reg, "Teilungspunkt fehlt"}; }
  int seam(const Reg& r, int a, int b) {     // Mantellinie bzw. Schraublinie auf der Fläche
    Vec3d p = pos(a), q = pos(b); double ta = ang(r.s, p), tb = ang(r.s, q), dt = std::remainder(tb - ta, 2 * kPi); if (std::fabs(dt) * r.s.r < 1e-4 || a < 0 || b < 0) return lineEdge(a, b);
    Vec3d e1, e2; frameOf(r.s.n, e1, e2); std::vector<Vec3d> x; for (int i = 0; i <= 8; i++) { if (i == 0) { x.push_back(p); continue; } if (i == 8) { x.push_back(q); continue; } double f = i / 8.0, s = (1 - f) * (p - r.s.p).dot(r.s.n) + f * (q - r.s.p).dot(r.s.n), th = ta + f * dt, rr = r.s.k == SK::Cone ? r.s.r + s * std::tan(r.s.al) : r.s.r; x.push_back(r.s.p + r.s.n * s + rr * (std::cos(th) * e1 + std::sin(th) * e2)); }
    return splineEdge(x, a, b, x[1] - x[0], x[8] - x[7]); }
  static Vec3d refDir(const Surf& s) { Vec3d a, b; frameOf(s.n, a, b); return a; }

  void region(Reg& r) {
    const Surf& s = r.s; bool same = !s.concave;
    if (s.k == SK::Plane) {
      Vec3d e1, e2; frameOf(s.n, e1, e2); std::vector<std::pair<double, size_t>> ar; for (size_t l = 0; l < r.loops.size(); l++) { auto v = loopVerts(r, l); double A = 0; for (size_t i = 0; i < v.size(); i++) { Vec3d a = X[v[i]] - s.p, b = X[v[(i + 1) % v.size()]] - s.p; A += a.dot(e1) * b.dot(e2) - a.dot(e2) * b.dot(e1); } ar.push_back({A, l}); }
      std::sort(ar.rbegin(), ar.rend()); if (ar.empty() || ar[0].first <= 0) throw RegionFail{r.id, "keine Außenkontur"}; std::vector<std::vector<OE>> ls; for (auto& a : ar) ls.push_back(loopEdges(r, a.second));
      int pl = w.put("PLANE(''," + Writer::r(w.place(s.p, s.n, e1)) + ")"); face(ls, pl, true, r.shell); rep.planes++; return; }
    if (s.k == SK::Sphere) {
      if (!r.full) { Vec3d e1, e2; frameOf(s.n, e1, e2); int pl = w.put("SPHERICAL_SURFACE(''," + Writer::r(w.place(s.p, e1, s.n)) + "," + Writer::num(s.r) + ")"); std::vector<std::vector<OE>> ls; std::vector<std::pair<double, size_t>> o; for (size_t l = 0; l < r.loops.size(); l++) { auto v = loopVerts(r, l); double A = 0; for (size_t i = 0; i < v.size(); i++) A += (X[v[i]] - s.p).cross(X[v[(i + 1) % v.size()]] - s.p).dot(s.n); o.push_back({A * (s.concave ? -1 : 1), l}); } std::sort(o.rbegin(), o.rend()); for (auto& a : o) ls.push_back(loopEdges(r, a.second)); face(ls, pl, same, r.shell); rep.spheres++; return; }
      int pl = w.put("SPHERICAL_SURFACE(''," + Writer::r(w.place(s.p, s.n, refDir(s))) + "," + Writer::num(s.r) + ")"); int np = nextExtra--; extra[np] = s.p + s.n * s.r;
      if (r.loops.empty()) { int sp = nextExtra--; extra[sp] = s.p - s.n * s.r; Vec3d e1, e2; frameOf(s.n, e1, e2); int A = circleEdge(sp, np, s.p, Vec3d(-e2), s.r), B = circleEdge(sp, np, s.p, e2, s.r);      // A über +e1, B über -e1
        face({{{B, true}, {A, false}}}, pl, same, r.shell); face({{{A, true}, {B, false}}}, pl, same, r.shell); rep.spheres += 2; return; }
      auto l = loopEdges(r, 0); int a = r.sv[0][0], b = r.sv[0][1]; auto mer = [&](int v) { Vec3d d = X[v] - s.p; Vec3d n = d.cross(s.n).normalized(); return circleEdge(v, np, s.p, n, s.r); }; int ea = mer(a), eb = mer(b);
      auto h1 = between(l, a, b, r.id), h2 = between(l, b, a, r.id); h1.push_back({eb, true}); h1.push_back({ea, false}); h2.push_back({ea, true}); h2.push_back({eb, false}); face({h1}, pl, same, r.shell); face({h2}, pl, same, r.shell); rep.spheres += 2; return; }
    int sf; if (s.k == SK::Cyl) sf = w.put("CYLINDRICAL_SURFACE(''," + Writer::r(w.place(s.p, s.n, refDir(s))) + "," + Writer::num(s.r) + ")");
    else sf = w.put("CONICAL_SURFACE(''," + Writer::r(w.place(s.p, s.n, refDir(s))) + "," + Writer::num(s.r) + "," + Writer::num(s.al) + ")");
    int& cnt = s.k == SK::Cyl ? rep.cylinders : rep.cones;
    if (!r.full) { size_t o = 0; double ba = -1; double sg = s.concave ? -1 : 1; for (size_t l = 0; l < r.loops.size(); l++) { auto v = loopVerts(r, l); double A = 0, u = sg * ang(s, X[v[0]]); for (size_t i = 0; i < v.size(); i++) { Vec3d q = X[v[(i + 1) % v.size()]]; double u2 = u + std::remainder(sg * ang(s, q) - u, 2 * kPi), h1 = (X[v[i]] - s.p).dot(s.n), h2 = (q - s.p).dot(s.n); A += u * h2 - u2 * h1; u = u2; } if (A > ba) { ba = A; o = l; } }
      std::vector<std::vector<OE>> ls{loopEdges(r, o)}; for (size_t l = 0; l < r.loops.size(); l++) if (l != o) ls.push_back(loopEdges(r, l)); face(ls, sf, same, r.shell); cnt++; return; }
    std::vector<OE> h[2]; auto T = loopEdges(r, r.top); int tA = r.sv[r.top][0], tB = r.sv[r.top][1], bA, bB; std::vector<OE> B;
    if (r.bot >= 0) { B = loopEdges(r, r.bot); bA = r.sv[r.bot][0]; bB = r.sv[r.bot][1]; } else { bA = bB = nextExtra--; extra[bA] = s.p - s.n * (s.r / std::tan(s.al)); }
    if (tA == tB) throw RegionFail{r.id, "Rand zu grob"};
    int S0 = seam(r, bA, tA), S1 = seam(r, bB, tB);
    if (r.bot >= 0) { h[0] = between(B, bA, bB, r.id); h[1] = between(B, bB, bA, r.id); }
    h[0].push_back({S1, true}); for (auto& e : between(T, tB, tA, r.id)) h[0].push_back(e); h[0].push_back({S0, false});
    h[1].push_back({S0, true}); for (auto& e : between(T, tA, tB, r.id)) h[1].push_back(e); h[1].push_back({S1, false});
    std::vector<std::vector<OE>> f[2] = {{h[0]}, {h[1]}}; double sg = s.concave ? -1 : 1;
    for (size_t l = 0; l < r.loops.size(); l++) if (r.wind[l] == 0) { Vec3d c = Vec3d::Zero(); auto v = loopVerts(r, l); for (int x : v) { Vec3d d = X[x] - s.p; c += (d - s.n * d.dot(s.n)).normalized(); } double u = sg * ang(s, s.p + c); double q = std::remainder(u - r.th0, 2 * kPi); f[q >= 0 ? 0 : 1].push_back(loopEdges(r, l)); }
    for (auto& x : f) { face(x, sf, same, r.shell); cnt++; }
  }
  void facets() {
    for (size_t f = 0; f < m.F.size(); f++) if (lab[f] < 0) {
      const Vec3i& F = m.F[f]; Vec3d a = X[F[0]], n = (X[F[1]] - a).cross(X[F[2]] - a); if (n.norm() < 1e-14) n = Vec3d::UnitZ(); n.normalize(); Vec3d x = X[F[1]] - a; x -= n * n.dot(x); if (x.norm() < 1e-9) { Vec3d y; frameOf(n, x, y); } x.normalize();
      int pl = w.put("PLANE(''," + Writer::r(w.place(a, n, x)) + ")"); face({{facetEdge(F[0], F[1]), facetEdge(F[1], F[2]), facetEdge(F[2], F[0])}}, pl, true, comp[f]); rep.facets++; } }
};
}  // namespace

StepReport exportStep(const std::string& path, const Part& part, const std::string& name, int maxFacets, const Progress& prog) {
  if (part.mesh.empty()) throw Error("Kein Modell zum Exportieren vorhanden.");
  report(prog, 0.02f, "Geometrie vorbereiten");
  Part w = part; std::string note; if (w.mesh.tag.size() != w.mesh.F.size()) w.mesh.tag.assign(w.mesh.F.size(), -1);
  bool inexact = false; for (auto& f : w.features) if (isSurface(f) && f.area > 0 && !f.exact) inexact = true;
  if (inexact) try { correct(w, {}, [&](float f, const char* s) { return !prog || prog(0.02f + 0.4f * f, s); }); } catch (const Error& e) { note = std::string("Automatische Korrektur nicht möglich: ") + e.what() + " "; }
  std::set<int> bad; std::map<int, std::string> why; std::map<int, Surf> surf; int notExact = 0;
  for (auto& f : w.features) if (isSurface(f)) { if (f.exact) surf[f.id] = surfOf(f); else if (f.area > 0) notExact++; }
  // Sicherheitsprüfung: nur Flächen, deren Netz wirklich auf der Sollform liegt
  { std::map<int, double> mx; for (size_t i = 0; i < w.mesh.F.size(); i++) { auto it = surf.find(w.mesh.tag[i]); if (it == surf.end()) continue; double& q = mx[it->first]; for (int k = 0; k < 3; k++) q = std::max(q, std::fabs(it->second.dist(w.mesh.V[w.mesh.F[i][k]].cast<double>()))); } for (auto& [i, d] : mx) if (d > 5e-4) { surf.erase(i); notExact++; } }
  std::vector<int> base(w.mesh.F.size()); for (size_t i = 0; i < base.size(); i++) base[i] = surf.count(w.mesh.tag[i]) ? w.mesh.tag[i] : -1;
  std::unique_ptr<Exporter> ex; report(prog, 0.45f, "Flächen beschreiben");
  for (int tries = 0;; tries++) {
    ex = std::make_unique<Exporter>(w); ex->m = w.mesh; ex->m.C.clear(); ex->m.N.clear(); ex->surf = surf; ex->lab = base; for (int& l : ex->lab) if (bad.count(l)) l = -1;
    reduceFree(ex->m, ex->lab, (size_t)std::max(maxFacets, 100)); ex->m.tag = ex->lab;
    int cur = -1;
    try { ex->prepare(); ex->collect(); ex->edges(); for (auto& r : ex->regs) { cur = r.id; ex->region(r); } cur = -1; report(prog, 0.7f, "Facetten schreiben"); ex->facets(); break; }
    catch (RegionFail& e) { bad.insert(e.id); why[e.id] = e.why; }
    catch (TopoError& e) { if (cur < 0) throw Error(std::string("STEP-Export fehlgeschlagen: ") + e.what()); bad.insert(cur); why[cur] = e.what(); }
    if (tries > 200) throw Error("STEP-Export fehlgeschlagen: Flächen konnten nicht beschrieben werden.");
  }
  Writer& W = ex->w; StepReport rep = ex->rep; bool closed = true; for (auto& f : ex->t.ff) for (int k = 0; k < 3; k++) closed &= f[k] >= 0;
  rep.solid = closed; using R = Writer; std::vector<int> items; size_t ns = ex->shellFaces.size();
  if (closed) {
    std::vector<double> vol(ns, 0); std::vector<BBox> bb(ns); for (size_t i = 0; i < ex->m.F.size(); i++) { auto& F = ex->m.F[i]; int c = ex->comp[i]; vol[c] += ex->X[F[0]].dot(ex->X[F[1]].cross(ex->X[F[2]])); bb[c].add(ex->m.V[F[0]]); }
    std::vector<int> shell(ns); std::vector<std::vector<int>> voids(ns); for (size_t i = 0; i < ns; i++) shell[i] = W.put("CLOSED_SHELL(''," + R::list(ex->shellFaces[i]) + ")");
    for (size_t i = 0; i < ns; i++) if (vol[i] < 0) { int o = -1; for (size_t j = 0; j < ns; j++) if (vol[j] > 0 && (bb[j].lo.array() <= bb[i].lo.array()).all() && (bb[j].hi.array() >= bb[i].hi.array()).all() && (o < 0 || vol[j] < vol[o])) o = (int)j; if (o >= 0) voids[o].push_back(W.put("ORIENTED_CLOSED_SHELL('',*," + R::r(shell[i]) + ",.T.)")); }
    for (size_t i = 0; i < ns; i++) if (vol[i] > 0) items.push_back(voids[i].empty() ? W.put("MANIFOLD_SOLID_BREP('" + stepString(name) + "'," + R::r(shell[i]) + ")") : W.put("BREP_WITH_VOIDS('" + stepString(name) + "'," + R::r(shell[i]) + "," + R::list(voids[i]) + ")"));
    if (items.empty()) throw Error("Die Oberfläche ist nach innen gerichtet. Bitte zuerst „Netz reparieren“ ausführen.");
  } else { std::vector<int> sh; for (auto& f : ex->shellFaces) sh.push_back(W.put("OPEN_SHELL(''," + R::list(f) + ")")); items.push_back(W.put("SHELL_BASED_SURFACE_MODEL('" + stepString(name) + "'," + R::list(sh) + ")")); }
  items.push_back(W.place(Vec3d::Zero(), Vec3d::UnitZ(), Vec3d::UnitX()));
  int ac = W.put("APPLICATION_CONTEXT('core data for automotive mechanical design processes')"); W.put("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000," + R::r(ac) + ")");
  int pc = W.put("PRODUCT_CONTEXT(''," + R::r(ac) + ",'mechanical')"), pr = W.put("PRODUCT('" + stepString(name) + "','" + stepString(name) + "',''," + R::list({pc}) + ")"); W.put("PRODUCT_RELATED_PRODUCT_CATEGORY('part',$," + R::list({pr}) + ")");
  int pf = W.put("PRODUCT_DEFINITION_FORMATION('',''," + R::r(pr) + ")"), dc = W.put("PRODUCT_DEFINITION_CONTEXT('part definition'," + R::r(ac) + ",'design')"), pd = W.put("PRODUCT_DEFINITION('design',''," + R::r(pf) + "," + R::r(dc) + ")"), ps = W.put("PRODUCT_DEFINITION_SHAPE('',''," + R::r(pd) + ")");
  int lu = W.put("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))"), au = W.put("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))"), su = W.put("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())"), un = W.put("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-05)," + R::r(lu) + ",'distance_accuracy_value','confusion accuracy')");
  int gc = W.put("(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((" + R::r(un) + "))GLOBAL_UNIT_ASSIGNED_CONTEXT((" + R::r(lu) + "," + R::r(au) + "," + R::r(su) + "))REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))");
  int sr = W.put(std::string(closed ? "ADVANCED_BREP_SHAPE_REPRESENTATION" : "MANIFOLD_SURFACE_SHAPE_REPRESENTATION") + "('" + stepString(name) + "'," + R::list(items) + "," + R::r(gc) + ")"); W.put("SHAPE_DEFINITION_REPRESENTATION(" + R::r(ps) + "," + R::r(sr) + ")");
  report(prog, 0.9f, "Datei schreiben");
  std::time_t now = std::time(nullptr); std::tm tm{}; localtime_r(&now, &tm); char ts[32]; std::strftime(ts, sizeof ts, "%Y-%m-%dT%H:%M:%S", &tm);
  std::string head = "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('" + stepString(name) + "'),'2;1');\nFILE_NAME('" + stepString(name) + "','" + ts + "',(''),(''),'Scany','Scany','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n", tail = "ENDSEC;\nEND-ISO-10303-21;\n";
  FILE* fp = std::fopen(path.c_str(), "wb"); if (!fp) throw Error("Die Datei konnte nicht angelegt werden: " + path);
  bool ok = std::fwrite(head.data(), 1, head.size(), fp) == head.size() && std::fwrite(W.b.data(), 1, W.b.size(), fp) == W.b.size() && std::fwrite(tail.data(), 1, tail.size(), fp) == tail.size(); ok = std::fclose(fp) == 0 && ok;
  if (!ok) { std::remove(path.c_str()); throw Error("Die Datei konnte nicht vollständig geschrieben werden (Speicher voll?)."); }
  if (notExact) note += std::to_string(notExact) + " erkannte Fläche(n) konnten nicht exakt rekonstruiert werden und wurden als Facetten geschrieben. ";
  for (int i : bad) { note += "Fläche " + std::to_string(i) + " als Facetten geschrieben (" + why[i] + "). "; }
  if (rep.facets) note += std::to_string(rep.facets) + " ebene Facetten für nicht erkannte Bereiche. ";
  if (!closed) note += "Das Teil ist nicht geschlossen und wurde als Flächenmodell exportiert.";
  while (!note.empty() && note.back() == ' ') note.pop_back();
  rep.note = note; report(prog, 1.f, "Fertig"); return rep;
}
}  // namespace scany::cad
