// Exakter Umbau: Randketten werden zu exakten Schnittkurven, betroffene Flächen im Parameterraum neu trianguliert.
#include <Eigen/Dense>
#include <algorithm>
#include <numeric>
#include <unordered_map>
#include "base/parallel.h"
#include "cad/cad_internal.h"
#include "cad/cdt.h"
#include "nanoflann.hpp"

namespace scany::cad {
using V2 = Eigen::Vector2d;

int circleSegments(double r) {
  double c = 1 - 0.0048 / std::max(r, 0.0048);
  int n = (int)std::ceil(kPi / std::acos(std::clamp(c, -1.0, 1.0 - 1e-12)));
  return (std::clamp(n, 96, 4096) + 7) / 8 * 8;
}

// ---- exakte Kurven --------------------------------------------------------------------------
namespace {
struct Curve { Surf base; double r = 0; bool circle = false; double s = 0; const Surf* other = nullptr; bool round = false; };

bool coaxial(const Surf& a, const Surf& b) {
  Vec3d d = b.p - a.p; double t = d.dot(a.n);
  return a.n.cross(b.n).norm() < 1e-7 && (d - a.n * t).norm() < 1e-6;
}
/// Umlaufende Grundfläche der Schnittkurve bestimmen; round=false: annähernd gerade Kurve
Curve curveOf(const Surf& A, const Surf& B, const Vec3d& near) {
  Curve c;
  auto rot = [](const Surf& s) { return s.k == SK::Cyl || s.k == SK::Cone; };
  auto atCircle = [&](const Vec3d& o, const Vec3d& n, double r) { c.round = c.circle = true; c.base.k = SK::Cyl; c.base.p = o; c.base.n = n; c.base.r = c.r = r; c.s = 0; };
  const Surf *S = A.k == SK::Sphere ? &A : B.k == SK::Sphere ? &B : nullptr, *O = S == &A ? &B : &A;
  if (S) {
    if (O->k == SK::Plane) { double d = O->dist(S->p); double q = S->r * S->r - d * d; if (q <= 0) throw TopoError("Kugel und Ebene schneiden sich nicht"); atCircle(S->p - O->n * d, O->n, std::sqrt(q)); return c; }
    if (O->k == SK::Sphere) { Vec3d v = O->p - S->p; double l = v.norm(); if (l < 1e-9) throw TopoError("konzentrische Kugeln"); double x = (l * l + S->r * S->r - O->r * O->r) / (2 * l), q = S->r * S->r - x * x; if (q <= 0) throw TopoError("Kugeln schneiden sich nicht"); atCircle(S->p + v / l * x, v / l, std::sqrt(q)); return c; }
    Surf ax = *O; ax.p = S->p; if (O->k == SK::Cyl && coaxial(*O, ax)) {
      double q = S->r * S->r - O->r * O->r; if (q <= 0) throw TopoError("Kugel und Zylinder schneiden sich nicht");
      double s0 = (near - S->p).dot(O->n), s = s0 > 0 ? std::sqrt(q) : -std::sqrt(q); Vec3d a = O->p + O->n * (S->p - O->p).dot(O->n); atCircle(a + O->n * s, O->n, O->r); return c; }
    c.base = *O; c.other = S; c.r = O->r; c.round = true; return c;
  }
  if (A.k == SK::Plane && B.k == SK::Plane) return c;
  if (rot(A) && rot(B)) {
    if (coaxial(A, B)) {
      const Surf &K = A.k == SK::Cone ? A : B, &Z = &K == &A ? B : A; if (K.k != SK::Cone) throw TopoError("koaxiale Zylinder schneiden sich nicht");
      double sg = Z.n.dot(K.n) > 0 ? 1 : -1, tz = Z.k == SK::Cone ? sg * std::tan(Z.al) : 0, off = (Z.p - K.p).dot(K.n), den = std::tan(K.al) - tz;   // r_K + s tanK = r_Z + (s-off) tz
      if (std::fabs(den) < 1e-6) throw TopoError("Kegel schneiden sich nicht");
      double s = (Z.r - off * tz - K.r) / den, r = K.r + s * std::tan(K.al); if (r <= 1e-6) throw TopoError("Kegel schneiden sich nicht");
      atCircle(K.p + K.n * s, Z.k == SK::Cyl ? Z.n : K.n, r); return c;
    }
    if (A.n.cross(B.n).norm() < 1e-4) return c;
    const Surf &x = A.r <= B.r ? A : B, &y = &x == &A ? B : A; c.base = x; c.other = &y; c.r = x.r; c.round = true; return c;
  }
  const Surf &R = rot(A) ? A : B, &P = rot(A) ? B : A;
  double cs = std::fabs(R.n.dot(P.n));
  if (cs < 0.02) return c;       // Achse parallel zur Ebene -> Mantellinie(n)
  if (cs > 1 - 1e-12) { double s = (P.p - R.p).dot(P.n) / R.n.dot(P.n), r = R.k == SK::Cone ? R.r + s * std::tan(R.al) : R.r; if (r <= 1e-6) throw TopoError("Kegel endet vor der Ebene"); atCircle(R.p + R.n * s, R.n, r); return c; }
  c.base = R; c.other = &P; c.r = R.r; c.round = true; return c;
}
double angleOf(const Curve& c, const Vec3d& e1, const Vec3d& e2, const Vec3d& x) { Vec3d d = x - c.base.p; return std::atan2(d.dot(e2), d.dot(e1)); }
Vec3d pointAt(const Curve& c, const Vec3d& e1, const Vec3d& e2, double th, double s0) {
  Vec3d u = std::cos(th) * e1 + std::sin(th) * e2;
  if (c.circle) return c.base.p + u * c.base.r;
  double ta = c.base.k == SK::Cone ? std::tan(c.base.al) : 0; Vec3d dir = c.base.n + u * ta, o = c.base.p + u * c.base.r; double s = s0;
  for (int i = 0; i < 60; i++) { Vec3d x = o + dir * s; double f = c.other->dist(x), g = c.other->grad(x).dot(dir); if (std::fabs(f) < 1e-12) return x; if (std::fabs(g) < 1e-7) break; double d = std::clamp(-f / g, -5.0, 5.0); s += d; if (std::fabs(d) < 1e-13) return o + dir * s; }
  Vec3d x = o + dir * s; if (std::fabs(c.other->dist(x)) > 1e-7) throw TopoError("Schnittkurve nicht bestimmbar"); return x;
}
/// Innere Punkte der exakten Kurve (geschlossen: alle Punkte)
std::vector<Vec3d> sampleCurve(const Surf& A, const Surf& B, const std::vector<Vec3d>& scan, bool closed, const Vec3d& p1, const Vec3d& p2, double hl) {
  std::vector<Vec3d> out; std::vector<Surf> both{A, B};
  Curve c = curveOf(A, B, scan[scan.size() / 2]);
  if (!c.round) {
    if (closed) throw TopoError("geschlossene Kette auf gerader Schnittlinie");
    double L = (p2 - p1).norm(); int n = std::clamp((int)std::lround(L / hl), 1, 4000);
    for (int i = 1; i < n; i++) { Vec3d x = p1 + (p2 - p1) * ((double)i / n); if (solvePoint(both, x) > 1e-6) throw TopoError("Schnittlinie nicht bestimmbar"); out.push_back(x); }
    return out;
  }
  Vec3d e1, e2; frameOf(c.base.n, e1, e2);
  int N = circleSegments(std::max(c.r, c.other && c.other->k == SK::Cyl ? c.r : c.r)); double st = 2 * kPi / N;
  // Winkelverlauf und Höhe s(θ) der Scankette
  std::vector<double> th(scan.size()), sv(scan.size()); double acc = angleOf(c, e1, e2, scan[0]); th[0] = acc;
  for (size_t i = 0; i < scan.size(); i++) { if (i) { double a = angleOf(c, e1, e2, scan[i]); acc += std::remainder(a - acc, 2 * kPi); th[i] = acc; } sv[i] = (scan[i] - c.base.p).dot(c.base.n); }
  std::vector<std::pair<double, double>> tab;
  if (!c.circle) { for (size_t i = 0; i < scan.size(); i++) tab.push_back({std::remainder(th[i], 2 * kPi), sv[i]}); std::sort(tab.begin(), tab.end()); }
  auto s0 = [&](double t) { if (tab.empty()) return 0.0; double q = std::remainder(t, 2 * kPi); auto it = std::lower_bound(tab.begin(), tab.end(), std::make_pair(q, -1e300)); if (it == tab.end()) it = tab.begin(); auto pr = it == tab.begin() ? std::prev(tab.end()) : std::prev(it); return std::fabs(std::remainder(it->first - q, 2 * kPi)) < std::fabs(std::remainder(pr->first - q, 2 * kPi)) ? it->second : pr->second; };
  if (closed) {
    double net = acc + std::remainder(th[0] - acc, 2 * kPi) - th[0];
    if (std::fabs(std::fabs(net) - 2 * kPi) > 0.1) throw TopoError("Randkurve umläuft die Achse nicht");
    for (int i = 0; i < N; i++) { double t = net > 0 ? i * st : -i * st; out.push_back(pointAt(c, e1, e2, t, s0(t))); }
    return out;
  }
  double t1 = angleOf(c, e1, e2, p1), t2 = angleOf(c, e1, e2, p2), net = acc - th[0];
  double sweep = std::remainder(t2 - t1 - net, 2 * kPi) + net;
  if (std::fabs(sweep) > 2 * kPi) throw TopoError("Kurvenbogen ungültig");
  if (std::fabs(net) > 0.35 && sweep * net < 0) throw TopoError("Kurvenbogen kehrt sich um");
  double te = t1 + sweep, lo = std::min(t1, te), hi = std::max(t1, te); std::vector<double> ts;
  for (int64_t k = (int64_t)std::ceil(lo / st + 0.3); k * st < hi - 0.3 * st; k++) ts.push_back(k * st);
  if (sweep < 0) std::reverse(ts.begin(), ts.end());
  for (double t : ts) out.push_back(pointAt(c, e1, e2, t, s0(t)));
  return out;
}

/// Umlaufzahl-Abfrage gegen gerichtete Kanten (nach y vorsortiert)
struct WindIndex {
  std::vector<std::pair<V2, V2>> e; std::vector<std::vector<int>> b; double y0 = 0, dy = 1;
  void build() {
    double lo = 1e300, hi = -1e300; for (auto& s : e) { lo = std::min({lo, s.first.y(), s.second.y()}); hi = std::max({hi, s.first.y(), s.second.y()}); }
    int n = std::clamp((int)e.size() / 2, 1, 2048); y0 = lo; dy = std::max((hi - lo) / n, 1e-12); b.assign(n + 1, {});
    for (int i = 0; i < (int)e.size(); i++) { int u = (int)((std::min(e[i].first.y(), e[i].second.y()) - y0) / dy), v = (int)((std::max(e[i].first.y(), e[i].second.y()) - y0) / dy); for (int k = std::max(0, u); k <= std::min(n, v); k++) b[k].push_back(i); }
  }
  int wind(const V2& p) const {
    if (e.empty()) return 0;
    double f = (p.y() - y0) / dy; if (f < 0 || f >= b.size()) return 0;
    int w = 0;
    for (int i : b[(int)f]) { const V2 &a = e[i].first, &c = e[i].second; double o = (c.x() - a.x()) * (p.y() - a.y()) - (c.y() - a.y()) * (p.x() - a.x()); if (a.y() <= p.y()) { if (c.y() > p.y() && o > 0) w++; } else if (c.y() <= p.y() && o < 0) w--; }
    return w;
  }
};
/// Punktgitter für Abstandsabfragen
struct NearGrid {
  double c; std::unordered_map<int64_t, std::vector<V2>> g; explicit NearGrid(double cell) : c(cell) {}
  static int64_t k(int64_t x, int64_t y) { return (x << 32) ^ (y & 0xffffffff); }
  void add(const V2& p) { g[k((int64_t)std::floor(p.x() / c), (int64_t)std::floor(p.y() / c))].push_back(p); }
  void addSeg(const V2& a, const V2& b) { int n = std::max(1, (int)std::ceil((b - a).norm() / (0.5 * c))); for (int i = 0; i < n; i++) add(a + (b - a) * ((double)i / n)); }
  bool near(const V2& p, double d) const { int64_t x = (int64_t)std::floor(p.x() / c), y = (int64_t)std::floor(p.y() / c); for (int i = -1; i <= 1; i++) for (int j = -1; j <= 1; j++) { auto it = g.find(k(x + i, y + j)); if (it == g.end()) continue; for (auto& q : it->second) if ((q - p).squaredNorm() < d * d) return true; } return false; }
};
double segDist(const V2& p, const V2& a, const V2& b) { V2 d = b - a; double t = std::clamp((p - a).dot(d) / std::max(d.squaredNorm(), 1e-300), 0.0, 1.0); return (p - a - d * t).norm(); }

struct Builder {
  const Mesh& in; const std::map<int, Surf>& surf; const RebuildSpec& sp;
  Topo t; std::vector<Vec3d> X; std::vector<Chain> ch; std::vector<Vec3i> outF; std::vector<int> outT;
  std::set<int> snap, rebuilt; std::vector<int> uf;                 // uf: verschmolzene Punkte
  struct CE { bool exact = false, proj = false, del = false, trim = false; std::vector<int> ids; Surf sb; int bp = -1; };
  std::vector<CE> ce; std::vector<int> borderPlane; std::vector<Surf> planes; std::vector<uint8_t> need;
  Builder(const Mesh& m, const std::map<int, Surf>& s, const RebuildSpec& r) : in(m), surf(s), sp(r) {}
  int find(int x) { if (x >= (int)uf.size()) return x; while (uf[x] != x) x = uf[x] = uf[uf[x]]; return x; }
  int addV(const Vec3d& x) { X.push_back(x); return (int)X.size() - 1; }

  /// Starre Bewegung einer verschobenen/gedrehten gekrümmten Fläche (Netzpunkte wandern für die Schnittsuche mit)
  bool motion(int r, Eigen::Isometry3d& T) {
    if (r < 0) return false; auto o = sp.old.find(r), n = surf.find(r); if (o == sp.old.end() || n == surf.end() || n->second.k == SK::Plane) return false;
    Surf a = o->second, b = n->second; Vec3d d = b.p - a.p; T.setIdentity(); if (a.k != SK::Sphere) { if (a.n.dot(b.n) < 0) a.n = -a.n; d -= b.n * d.dot(b.n); T.linear() = Eigen::Quaterniond::FromTwoVectors(a.n, b.n).toRotationMatrix(); }
    if (d.norm() < 1e-9 && (a.k == SK::Sphere || a.n.cross(b.n).norm() < 1e-12)) return false; T.translation() = a.p + d - T.linear() * a.p; return true; }
  void borderPlanes() {
    borderPlane.assign(in.V.size(), -1);
    std::unordered_map<int, int> nx; for (size_t f = 0; f < in.F.size(); f++) for (int k = 0; k < 3; k++) if (t.ff[f][k] < 0) nx[in.F[f][k]] = in.F[f][(k + 1) % 3];
    std::vector<std::vector<int>> loops; std::set<int> seen;
    std::vector<int> starts; for (auto& [a, b] : nx) starts.push_back(a); std::sort(starts.begin(), starts.end());
    for (int s : starts) { if (seen.count(s)) continue; std::vector<int> l; int v = s; while (seen.insert(v).second) { l.push_back(v); auto it = nx.find(v); if (it == nx.end()) break; v = it->second; } loops.push_back(l); }
    std::sort(loops.begin(), loops.end(), [](auto& a, auto& b) { return a.size() > b.size(); });
    double lim = std::max(3 * sp.tol, 0.8 * sp.h);
    auto dev = [&](const std::vector<int>& l, const Surf& s, double& mx) { double e = 0; mx = 0; for (int v : l) { double d = std::fabs(s.dist(X[v])); e += d * d; mx = std::max(mx, d); } return std::sqrt(e / l.size()); };
    for (auto& l : loops) {
      if (l.size() < 6) continue;
      int id = -1; double mx;
      for (size_t i = 0; i < planes.size() && id < 0; i++) if (dev(l, planes[i], mx) < lim && mx < 3 * lim) id = (int)i;
      if (id < 0) {
        FitPts q; for (int v : l) { q.x.push_back(X[v]); q.n.push_back(Vec3d::Zero()); q.w.push_back(1); }
        for (size_t i = 0; i < l.size(); i++) q.n[0] += X[l[i]].cross(X[l[(i + 1) % l.size()]]);
        Surf s; double r; if (!fitPlane(q, s, &r) || dev(l, s, mx) > lim || mx > 3 * lim) continue;
        // parallel zu vorhandenen Flächen ausrichten
        double best = std::cos(rad(3)); Vec3d n = s.n;
        for (auto& [k, u] : surf) if (snap.count(k) && u.k != SK::Sphere) { double c = s.n.dot(u.n); if (std::fabs(c) > best) { best = std::fabs(c); n = c > 0 ? u.n : Vec3d(-u.n); } }
        s.n = n; id = (int)planes.size(); planes.push_back(s);
      }
      for (int v : l) borderPlane[v] = id;
    }
  }

  void run(const Progress& prog, Mesh& out) {
    t = buildTopo(in); X.resize(in.V.size());
    for (size_t i = 0; i < in.V.size(); i++) X[i] = in.V[i].cast<double>();
    ch = traceChains(in, t, sp.lab);
    snap = sp.snap;
    // gekrümmte Nachbarn müssen mit umgebaut werden
    for (bool more = true; more;) { more = false; for (auto& c : ch) if (c.a >= 0 && c.b >= 0) for (int k = 0; k < 2; k++) { int x = k ? c.a : c.b, y = k ? c.b : c.a; if (snap.count(x) && !snap.count(y) && surf.at(y).k != SK::Plane) { snap.insert(y); more = true; } } }
    borderPlanes();
    size_t nv0 = X.size(); uf.resize(nv0); std::iota(uf.begin(), uf.end(), 0);
    ce.resize(ch.size());
    std::map<int, std::vector<std::pair<int, Surf>>> nodeS;    // Knoten -> Flächen (Schlüssel, Fläche)
    auto addS = [&](int v, int key, const Surf& s) { auto& l = nodeS[v]; for (auto& e : l) if (e.first == key) return; l.push_back({key, s}); };
    for (size_t i = 0; i < ch.size(); i++) {
      Chain& c = ch[i]; CE& e = ce[i];
      bool sa = c.a >= 0 && snap.count(c.a), sb = c.b >= 0 && snap.count(c.b);
      if (c.a == kGone || c.b == kGone) {
        if (c.a < 0) { if (c.a == kFree || c.b == kFree) throw TopoError("Lücke grenzt an Freiform"); continue; }
        if (!c.closed) throw TopoError("Lücke am Flächenrand", c.a);
        e.del = true; continue; }
      if (c.a >= 0 && c.b >= 0 && (sa || sb || sp.force.count(std::minmax(c.a, c.b)))) { e.exact = true; e.sb = surf.at(c.b); }
      else if (c.b == kBorder && sa) { int bp = borderPlane[c.v[c.v.size() / 2]]; bool same = bp >= 0; for (int v : c.v) same = same && borderPlane[v] == bp;
        if (same) { e.exact = true; e.bp = bp; e.sb = planes[bp]; const Surf& s = surf.at(c.a); if (s.k == SK::Plane && std::fabs(s.n.dot(e.sb.n)) > 0.97) { e.exact = false; e.proj = true; } }
        else e.proj = true; }
      else if (sa || sb) e.proj = true;
      if (!c.closed) for (int v : {c.v.front(), c.v.back()}) {
        if (e.exact) { addS(v, c.a, surf.at(c.a)); addS(v, e.bp >= 0 ? -100 - e.bp : c.b, e.sb); }
        else if (e.proj) { int r = sa ? c.a : c.b; addS(v, r, surf.at(r)); }
      }
    }
    // Knoten auf exakte Ecken setzen
    std::set<int> movedNode;
    for (auto& [v, l] : nodeS) {
      std::vector<Surf> s; for (auto& e : l) s.push_back(e.second);
      Vec3d x = X[v]; Eigen::Isometry3d M; for (auto& e : l) if (motion(e.first, M)) { x = M * x; break; }
      double r = solvePoint(s, x);
      if (r > (s.size() > 3 ? 0.5 : 1e-6) || (s.size() <= 3 && !x.allFinite())) throw TopoError("Ecke nicht bestimmbar", pickRegion(l));
      X[v] = x; movedNode.insert(v);
    }
    // sehr kurze, umgekehrte Ketten zu einem Punkt zusammenziehen
    for (size_t i = 0; i < ch.size(); i++) if (ce[i].exact && !ch[i].closed) {
      int a = find(ch[i].v.front()), b = find(ch[i].v.back()); if (a == b) continue;
      double L = 0; for (size_t k = 0; k + 1 < ch[i].v.size(); k++) L += (in.V[ch[i].v[k]] - in.V[ch[i].v[k + 1]]).norm();
      double d = (X[a] - X[b]).norm(); double dir = (X[b] - X[a]).dot((in.V[ch[i].v.back()] - in.V[ch[i].v.front()]).cast<double>());
      if (d < 2e-3 || (L < 2 * sp.h + 0.6 && dir < 0 && d < 1.0)) {
        std::vector<Surf> s; std::set<int> ks; for (int v : {ch[i].v.front(), ch[i].v.back()}) for (auto& e : nodeS[v]) if (ks.insert(e.first).second) s.push_back(e.second);
        Vec3d x = 0.5 * (X[a] + X[b]); if (solvePoint(s, x) < 0.3 && d >= 2e-3) X[a] = x;
        uf[b] = a;
      }
    }
    report(prog, 0.3f, "Kanten berechnen");
    std::vector<uint8_t> gone(nv0, 0);        // alte Punkte exakter Ketten
    for (size_t i = 0; i < ch.size(); i++) {
      Chain& c = ch[i]; CE& e = ce[i];
      if (e.del) { for (int v : c.v) gone[v] = 1; continue; }
      if (e.exact) {
        for (int v : c.v) gone[v] = 1;
        std::vector<Vec3d> scan; for (int v : c.v) scan.push_back(in.V[v].cast<double>());
        Eigen::Isometry3d M; bool sm = c.b >= 0 && surf.at(c.b).r > 0 && surf.at(c.b).r < surf.at(c.a).r; if (motion(sm ? c.b : c.a, M) || motion(sm ? c.a : c.b, M)) for (auto& x : scan) x = M * x;
        int r = snap.count(c.a) ? c.a : c.b;
        try {
          Vec3d p1 = X[find(c.v.front())], p2 = X[find(c.v.back())];
          if (!c.closed && find(c.v.front()) == find(c.v.back()) && c.v.size() < 4 + 3 / sp.h) { e.ids = {find(c.v.front())}; continue; }
          const Surf& A = surf.at(c.a);
          if (!c.closed && !curveOf(A, e.sb, scan[scan.size() / 2]).round) {
            Vec3d sd = scan.back() - scan.front(); if (sd.norm() > 2 * sp.h + 0.6 && sd.dot(p2 - p1) < 0) throw TopoError("Kante kehrt sich um"); }
          std::vector<Vec3d> q = sampleCurve(A, e.sb, scan, c.closed, p1, p2, std::max(1.5 * sp.h, 0.6));
          if (!c.closed) e.ids.push_back(find(c.v.front()));
          for (auto& x : q) e.ids.push_back(addV(x));
          if (!c.closed) e.ids.push_back(find(c.v.back()));
        } catch (TopoError& te) { throw TopoError(te.what(), r); }
      } else {
        e.ids = c.v; for (int& v : e.ids) v = find(v);
        // Hat sich ein Endpunkt weit verschoben, überholte Zwischenpunkte entfernen (nicht an Freiform: dort hängen Dreiecke daran)
        if (!c.closed && c.a >= 0 && c.b != kFree && c.b != kGone) for (int side = 0; side < 2; side++) {
          size_t n = c.v.size(); auto at = [&](size_t k) { return c.v[side ? n - 1 - k : k]; }; int v0 = at(0); Vec3d o = in.V[v0].cast<double>(), x0 = X[find(v0)]; if ((x0 - o).norm() < 0.2 * sp.h) continue;
          Vec3d d = in.V[at(std::min<size_t>(n - 1, 6))].cast<double>() - o; if (d.norm() < 1e-9) continue; d.normalize(); size_t k = 1;
          while (k + 1 < n && (in.V[at(k)].cast<double>() - x0).dot(d) < 0.25 * sp.h && !gone[at(k)]) { gone[at(k)] = 1; k++; e.trim = true; }
          if (k + 1 == n && (X[find(at(k))] - x0).dot(d) < 0 && (x0 - o).norm() > sp.h) throw TopoError("Kante kehrt sich um", c.a); }
        if (e.trim) { e.ids.clear(); for (size_t k = 0; k < c.v.size(); k++) if (k == 0 || k + 1 == c.v.size() || !gone[c.v[k]]) e.ids.push_back(find(c.v[k])); }
        if (e.proj) { const Surf& s = surf.at(c.a >= 0 && snap.count(c.a) ? c.a : c.b); for (size_t k = c.closed ? 0 : 1; k + (c.closed ? 0 : 1) < c.v.size(); k++) X[c.v[k]] = s.project(X[c.v[k]]); }
      }
    }
    // Zusammenhangskomponenten je Fläche
    auto& rebuildR = rebuilt;
    std::vector<int> comp(in.F.size(), -1), st; int nc = 0;
    std::vector<int> cReg; std::vector<std::vector<int>> cFaces;
    rebuildR = snap; for (size_t i = 0; i < ch.size(); i++) if (ce[i].exact || ce[i].del || ce[i].trim) { rebuildR.insert(ch[i].a); if (ch[i].b >= 0) rebuildR.insert(ch[i].b); }
    for (size_t f = 0; f < in.F.size(); f++) if (comp[f] < 0 && sp.lab[f] >= 0 && rebuildR.count(sp.lab[f])) {
      st.assign(1, (int)f); comp[f] = nc; for (size_t j = 0; j < st.size(); j++) for (int k = 0; k < 3; k++) { int g = t.ff[st[j]][k]; if (g >= 0 && comp[g] < 0 && sp.lab[g] == sp.lab[f]) { comp[g] = nc; st.push_back(g); } }
      cReg.push_back(sp.lab[f]); cFaces.push_back(st); nc++; }
    std::vector<std::vector<std::pair<int, int>>> cEdges(nc); std::vector<std::vector<int>> cChains(nc);
    for (size_t i = 0; i < ch.size(); i++) {
      auto& ids = ce[i].ids; size_t n = ids.size();
      auto put = [&](int cc, bool rev) { if (cc < 0) return; cChains[cc].push_back((int)i); for (size_t k = 0; k + (ch[i].closed ? 0 : 1) < n; k++) { int a = ids[k], b = ids[(k + 1) % n]; if (a == b) continue; cEdges[cc].push_back(rev ? std::make_pair(b, a) : std::make_pair(a, b)); } };
      put(ch[i].fa >= 0 ? comp[ch[i].fa] : -1, false); put(ch[i].fb >= 0 ? comp[ch[i].fb] : -1, true);
    }
    // unveränderte Dreiecke
    for (size_t f = 0; f < in.F.size(); f++) if (comp[f] < 0 && sp.lab[f] != kGone) { outF.push_back(in.F[f]); outT.push_back(sp.orig[f]); }
    report(prog, 0.45f, "Flächen aufbauen");
    for (int c = 0; c < nc; c++) {
      try {
        const Surf& s = surf.at(cReg[c]);
        if (s.k == SK::Plane) planar(c, cReg[c], s, cFaces[c], cEdges[c], cChains[c], gone);
        else if (s.k == SK::Sphere) sphere(cReg[c], s, cFaces[c], cEdges[c]);
        else revolved(cReg[c], s, cFaces[c], cEdges[c]);
      } catch (TopoError& te) { throw TopoError(te.what(), te.region >= 0 ? te.region : cReg[c]); }
      if ((c & 7) == 0) report(prog, 0.45f + 0.4f * c / nc, "Flächen aufbauen");
    }
    finish(out, nv0);
  }
  int pickRegion(const std::vector<std::pair<int, Surf>>& l) { for (auto& e : l) if (sp.snap.count(e.first) && e.second.k != SK::Plane) return e.first; for (auto& e : l) if (snap.count(e.first)) return e.first; return l.empty() ? -1 : l[0].first; }

  void emit(int reg, const std::vector<std::array<int, 3>>& tr, const std::vector<int>& gid) {
    for (auto& a : tr) { Vec3i f(gid[a[0]], gid[a[1]], gid[a[2]]); if (f[0] == f[1] || f[1] == f[2] || f[2] == f[0]) continue; outF.push_back(f); outT.push_back(reg); } }

  void planar(int c, int reg, const Surf& s, const std::vector<int>& faces, const std::vector<std::pair<int, int>>& edges, const std::vector<int>& chains, const std::vector<uint8_t>& gone) {
    Vec3d e1, e2; frameOf(s.n, e1, e2); bool sn = snap.count(reg) > 0;
    auto to2 = [&](const Vec3d& x) { Vec3d d = x - s.p; return V2(d.dot(e1), d.dot(e2)); };
    WindIndex W, W0; for (auto& [a, b] : edges) W.e.push_back({to2(X[a]), to2(X[b])}); W.build();
    // Kontur vor der Änderung: nur was vorher innen lag und jetzt außen liegt, fällt weg
    for (int i : chains) { bool L = ch[i].a == reg; auto& v = ch[i].v; for (size_t k = 0; k + (ch[i].closed ? 0 : 1) < v.size(); k++) { V2 a = to2(in.V[v[k]].cast<double>()), b = to2(in.V[v[(k + 1) % v.size()]].cast<double>()); W0.e.push_back(L ? std::make_pair(a, b) : std::make_pair(b, a)); } } W0.build();
    double band = std::max(1.1 * sp.h, 0.3), wide = 1.2 * transitionWidth(sp.tol, sp.h); NearGrid G(band), G2(wide);
    for (int i : chains) if (ce[i].exact || ce[i].del) {
      auto& ids = ce[i].ids; for (size_t k = 0; k + (ch[i].closed ? 0 : 1) < ids.size(); k++) G.addSeg(to2(X[ids[k]]), to2(X[ids[(k + 1) % ids.size()]])); if (!ids.empty()) G.add(to2(X[ids.back()]));
      for (int v : ch[i].v) { V2 q = to2(in.V[v].cast<double>()); G.add(q); if (!sn) G2.add(q); } }
    // erhaltene Dreiecke: weit genug von geänderten Rändern und innerhalb der neuen Kontur
    std::vector<uint8_t> keep(faces.size(), 0);
    std::unordered_map<int, uint8_t> onLoop; for (auto& [a, b] : edges) onLoop[a] = 1;
    parallelFor(faces.size(), 512, [&](size_t i) {
      int f = faces[i]; bool own = sp.orig[f] == reg; if (!own && sn) return;
      V2 p[3]; bool nr = false; for (int k = 0; k < 3; k++) { int v = in.F[f][k]; if (gone[v] || find2(v) != v) return; p[k] = to2(X[v]); nr |= G.near(p[k], band) || (!own && G2.near(p[k], wide)); }
      if (nr) return;
      V2 u = p[1] - p[0], w = p[2] - p[0]; double ar = u.x() * w.y() - u.y() * w.x(); if (sn && ar < 0.02 * std::max({u.squaredNorm(), w.squaredNorm(), (w - u).squaredNorm()})) return;
      V2 cc = (p[0] + p[1] + p[2]) / 3; if (W.wind(cc) != 1 && (sn || W0.wind(cc) == 1)) return;
      keep[i] = 1;
    });
    // umgeklappte Stellen samt Umgebung freigeben
    if (sn) { std::unordered_map<int, uint8_t> flip; for (size_t i = 0; i < faces.size(); i++) if (!keep[i]) { V2 p[3]; for (int k = 0; k < 3; k++) p[k] = to2(X[in.F[faces[i]][k]]); V2 u = p[1] - p[0], w = p[2] - p[0]; if (u.x() * w.y() - u.y() * w.x() < 0.02 * u.squaredNorm()) for (int k = 0; k < 3; k++) flip[in.F[faces[i]][k]] = 1; }
      if (!flip.empty()) for (size_t i = 0; i < faces.size(); i++) if (keep[i]) for (int k = 0; k < 3; k++) if (flip.count(in.F[faces[i]][k])) keep[i] = 0; }
    std::unordered_map<uint64_t, int> E; auto key = [](int a, int b) { return ((uint64_t)(uint32_t)a << 32) | (uint32_t)b; };
    for (auto& [a, b] : edges) E[key(a, b)]++;
    std::unordered_map<int, uint8_t> Kf; Kf.reserve(faces.size());
    for (size_t i = 0; i < faces.size(); i++) if (keep[i]) Kf[faces[i]] = 1;
    for (size_t i = 0; i < faces.size(); i++) if (keep[i]) {
      int f = faces[i]; outF.push_back(in.F[f]); outT.push_back(reg);
      for (int k = 0; k < 3; k++) { int v = in.F[f][k]; if (sn && !onLoop.count(v)) X[v] = s.project(X[v]); int g = t.ff[f][k]; if (g >= 0 && Kf.count(g)) continue; int a = v, b = in.F[f][(k + 1) % 3]; auto it = E.find(key(a, b)); if (it != E.end() && it->second > 0) it->second--; else E[key(b, a)]++; }
    }
    std::unordered_map<int, int> loc; std::vector<int> gid; std::vector<V2> P; std::vector<std::array<int, 3>> cs;
    auto L = [&](int g) { auto [it, nw] = loc.emplace(g, (int)gid.size()); if (nw) { gid.push_back(g); P.push_back(to2(X[g])); } return it->second; };
    std::vector<std::pair<uint64_t, int>> el(E.begin(), E.end()); std::sort(el.begin(), el.end());
    for (auto& [k, n] : el) if (n > 0) cs.push_back({L((int)(k >> 32)), L((int)(k & 0xffffffff)), n});
    if (cs.empty()) return;
    Cdt D(P); for (auto& q : cs) for (int i = 0; i < q[2]; i++) D.constrain(q[0], q[1]);
    emit(reg, D.inside(), gid);
  }
  int find2(int v) const { while (uf[v] != v) v = uf[v]; return v; }

  std::vector<std::vector<int>> cycles(const std::vector<std::pair<int, int>>& edges) {
    std::multimap<int, int> nx; for (auto& [a, b] : edges) nx.emplace(a, b);
    std::vector<std::vector<int>> out;
    while (!nx.empty()) { auto it = nx.begin(); int s = it->first, v = s; std::vector<int> l; while (true) { auto j = nx.find(v); if (j == nx.end()) throw TopoError("offene Kontur"); l.push_back(v); v = j->second; nx.erase(j); if (v == s) break; } out.push_back(std::move(l)); }
    return out;
  }

  void revolved(int reg, const Surf& s, const std::vector<int>& faces, const std::vector<std::pair<int, int>>& edges) {
    Vec3d e1, e2; frameOf(s.n, e1, e2); double sg = s.concave ? -1 : 1, sa = std::sin(s.al), ca = std::cos(s.al), ta = std::tan(s.al);
    bool cone = s.k == SK::Cone; double sApex = cone ? -s.r / ta : -1e300;
    auto par = [&](const Vec3d& x) { Vec3d d = x - s.p; return V2(sg * std::atan2(d.dot(e2), d.dot(e1)), d.dot(s.n)); };
    auto inv = [&](const V2& q) { double th = sg * q.x(), r = cone ? s.r + q.y() * ta : s.r; return Vec3d(s.p + s.n * q.y() + (std::cos(th) * e1 + std::sin(th) * e2) * r); };
    auto map = [&](const V2& q) -> V2 { if (!cone) return V2(q.x() * s.r, q.y()); double L = (q.y() - sApex) / ca, f = q.x() * sa; return V2(L * std::sin(f), L * std::cos(f)); };
    struct Cy { std::vector<int> id; std::vector<V2> q; int w; double u0, u1; };
    std::vector<Cy> cy; double smin = 1e300, smax = -1e300;
    for (auto& l : cycles(edges)) {
      Cy c; c.id = l; double u = 0; for (size_t i = 0; i < l.size(); i++) { V2 q = par(X[l[i]]); if (cone && q.y() - sApex < 1e-9) throw TopoError("Kegelspitze auf dem Rand"); u = i ? u + std::remainder(q.x() - u, 2 * kPi) : q.x(); c.q.push_back(V2(u, q.y())); smin = std::min(smin, q.y()); smax = std::max(smax, q.y()); }
      double net = u + std::remainder(c.q[0].x() - u, 2 * kPi) - c.q[0].x(); c.w = (int)std::lround(net / (2 * kPi)); c.u0 = 1e300; c.u1 = -1e300; for (auto& q : c.q) { c.u0 = std::min(c.u0, q.x()); c.u1 = std::max(c.u1, q.x()); } cy.push_back(std::move(c)); }
    if (cy.empty()) throw TopoError("geschlossene Mantelfläche ohne Rand");
    int bot = -1, top = -1; for (int i = 0; i < (int)cy.size(); i++) { if (cy[i].w == 1) { if (bot >= 0) throw TopoError("mehrere Ränder"); bot = i; } else if (cy[i].w == -1) { if (top >= 0) throw TopoError("mehrere Ränder"); top = i; } else if (cy[i].w) throw TopoError("Kontur ungültig"); }
    std::vector<V2> Q; std::vector<int> gid; std::vector<std::pair<int, int>> cs;
    auto add = [&](const V2& q, int g) { Q.push_back(q); gid.push_back(g); return (int)Q.size() - 1; };
    double g = std::max(in.C.empty() ? 3 * sp.h : 1.8 * sp.h, in.C.empty() ? 1.5 : 0.7); double U0, U1;
    if (top >= 0 || bot >= 0) {
      bool apex = bot < 0; if (apex && !cone) throw TopoError("Zylinder ohne zweiten Rand"); if (top < 0) throw TopoError("Rand fehlt");
      const Cy& T = cy[top]; int nT = (int)T.id.size(), j0 = 0, i0 = 0;
      auto clear = [&](double u) { double m = 1e9; for (auto& c : cy) if (c.w == 0) { double mid = 0.5 * (c.u0 + c.u1), hw = 0.5 * (c.u1 - c.u0); m = std::min(m, std::fabs(std::remainder(u - mid, 2 * kPi)) - hw); } return m; };
      std::vector<int> poly; auto ang = [](double a, double b) { return std::fabs(std::remainder(a - b, 2 * kPi)); };
      double ub, sb; int apexId = -1;
      if (!apex) {
        const Cy& B = cy[bot]; double bc = -1e9; for (int i = 0; i < (int)B.id.size(); i++) { double m = clear(B.q[i].x()); if (m > bc + 1e-9) { bc = m; i0 = i; } if (cy.size() == 2) break; }
        for (int j = 0; j < nT; j++) if (ang(T.q[j].x(), B.q[i0].x()) < ang(T.q[j0].x(), B.q[i0].x()) - 1e-12) j0 = j;
        ub = B.q[i0].x(); sb = B.q[i0].y(); int nB = (int)B.id.size();
        for (int k = 0; k <= nB; k++) { int i = (i0 + k) % nB; double u = B.q[i].x() + (i0 + k >= nB ? 2 * kPi : 0); poly.push_back(add(V2(u, B.q[i].y()), B.id[i])); }
      } else {
        double bc = -1e9; for (int j = 0; j < nT; j++) { double m = clear(T.q[j].x()); if (m > bc + 1e-9) { bc = m; j0 = j; } if (cy.size() == 1) break; }
        ub = T.q[j0].x() - 2 * kPi; sb = sApex; apexId = addV(s.p + s.n * sApex); poly.push_back(add(V2(ub, sb), apexId));
      }
      double ut = ub + 2 * kPi + std::remainder(T.q[j0].x() - ub, 2 * kPi), stp = T.q[j0].y();
      double len = std::hypot(std::remainder(ut - ub, 2 * kPi) * s.r, stp - sb); int ns = std::clamp((int)std::lround(len / g), 1, 400); std::vector<int> seam;
      for (int k = 1; k < ns; k++) { double f = (double)k / ns; V2 q(ub + 2 * kPi + f * (ut - ub - 2 * kPi), sb + f * (stp - sb)); int id = addV(inv(q)); seam.push_back(id); poly.push_back(add(q, id)); }
      for (int k = 0; k <= nT; k++) { int j = (j0 + k) % nT; double u = T.q[j].x() - T.q[j0].x() + ut - (j0 + k >= nT ? 2 * kPi : 0); poly.push_back(add(V2(u, T.q[j].y()), T.id[j])); }
      for (int k = ns - 1; k >= 1; k--) { double f = (double)k / ns; poly.push_back(add(V2(ub + f * (ut - ub - 2 * kPi), sb + f * (stp - sb)), seam[k - 1])); }
      for (size_t k = 0; k < poly.size(); k++) cs.push_back({poly[k], poly[(k + 1) % poly.size()]});
      U0 = ub; U1 = ub + 2 * kPi; if (apex) smin = std::min(smin, sApex);
    } else {
      size_t o = 0; double ba = -1; for (size_t i = 0; i < cy.size(); i++) { double a = 0; for (size_t k = 0; k < cy[i].q.size(); k++) { const V2 &x = cy[i].q[k], &y = cy[i].q[(k + 1) % cy[i].q.size()]; a += x.x() * y.y() - x.y() * y.x(); } if (a > ba) { ba = a; o = i; } }
      U0 = cy[o].u0; U1 = cy[o].u1;
      if (cone && (U1 - U0) * sa > 2 * kPi) throw TopoError("Kegelabwicklung überlappt");
      std::swap(cy[0], cy[o]);
    }
    for (size_t i = 0; i < cy.size(); i++) if (cy[i].w == 0) {
      double mid = 0.5 * (cy[i].u0 + cy[i].u1), want = 0.5 * (U0 + U1), sh = 2 * kPi * std::round((want - mid) / (2 * kPi)); std::vector<int> l; for (size_t k = 0; k < cy[i].id.size(); k++) l.push_back(add(cy[i].q[k] + V2(sh, 0), cy[i].id[k])); for (size_t k = 0; k < l.size(); k++) cs.push_back({l[k], l[(k + 1) % l.size()]}); }
    // Stützpunkte im Inneren (halten Krümmung und Farbverlauf)
    double rm = cone ? std::max(s.r + smin * ta, s.r + smax * ta) : s.r; int N = circleSegments(rm); double du = 2 * kPi / N;
    std::vector<std::pair<V2, V2>> seg; for (auto& [a, b] : cs) seg.push_back({map(Q[a]), map(Q[b])});
    WindIndex W; W.e = seg; W.build();
    int rows = std::clamp((int)std::lround((smax - smin) / ca / g), 1, 400); std::vector<V2> cand; int64_t k0 = (int64_t)std::ceil(U0 / du), k1 = (int64_t)std::floor(U1 / du);
    if ((U1 - U0) > 0 && rows > 1) for (int r = 1; r < rows; r++) { double sv = smin + (smax - smin) * r / rows, rr = cone ? s.r + sv * ta : s.r; int64_t skip = 1; while (rr * du * skip * 2 < 0.1 && skip < 8) skip *= 2; for (int64_t k = k0; k <= k1; k++) if (k % skip == 0) cand.push_back(V2(k * du, sv)); }
    std::vector<uint8_t> ok(cand.size(), 0);
    parallelFor(cand.size(), 64, [&](size_t i) { V2 p = map(cand[i]); if (W.wind(p) != 1) return; double rr = cone ? s.r + cand[i].y() * ta : s.r, lim = 0.45 * std::min(g, std::max(rr * du, 0.1)); for (auto& e : seg) if (segDist(p, e.first, e.second) < lim) return; ok[i] = 1; });
    for (size_t i = 0; i < cand.size(); i++) if (ok[i]) add(cand[i], addV(inv(cand[i])));
    std::vector<V2> P(Q.size()); for (size_t i = 0; i < Q.size(); i++) P[i] = map(Q[i]);
    Cdt D(P); for (auto& [a, b] : cs) D.constrain(a, b);
    emit(reg, D.inside(), gid);
  }

  void sphere(int reg, const Surf& s, const std::vector<int>& faces, const std::vector<std::pair<int, int>>& edges) {
    int N = circleSegments(s.r); double dt = 2 * kPi / N;
    auto cyc = cycles(edges);
    if (cyc.empty()) {     // vollständige Kugel: Längen-/Breitengrade
      int M = N / 2; std::vector<int> prev; int north = addV(s.p + Vec3d(0, 0, s.r)); auto put = [&](int a, int b, int c) { Vec3i f = s.concave ? Vec3i(a, c, b) : Vec3i(a, b, c); outF.push_back(f); outT.push_back(reg); };
      for (int i = 1; i < M; i++) { std::vector<int> cur(N); double t0 = kPi * i / M; for (int k = 0; k < N; k++) cur[k] = addV(s.p + s.r * Vec3d(std::sin(t0) * std::cos(k * dt), std::sin(t0) * std::sin(k * dt), std::cos(t0))); for (int k = 0; k < N; k++) { int k2 = (k + 1) % N; if (i == 1) put(north, cur[k], cur[k2]); else { put(prev[k], cur[k], cur[k2]); put(prev[k], cur[k2], prev[k2]); } } prev = cur; }
      int south = addV(s.p - Vec3d(0, 0, s.r)); for (int k = 0; k < N; k++) put(prev[k], south, prev[(k + 1) % N]); return; }
    // Projektionspol außerhalb der Fläche wählen
    std::vector<Vec3d> dir; Vec3d mean = Vec3d::Zero(); size_t stp = std::max<size_t>(1, faces.size() / 400);
    for (size_t i = 0; i < faces.size(); i += stp) { Vec3d d = (in.V[in.F[faces[i]][0]].cast<double>() - s.p).normalized(); dir.push_back(d); mean += d; }
    std::vector<Vec3d> cand; if (mean.norm() > 1e-6) cand.push_back(-mean.normalized());
    for (auto& l : cyc) { Vec3d c = Vec3d::Zero(), a = Vec3d::Zero(); for (size_t i = 0; i < l.size(); i++) { dir.push_back((X[l[i]] - s.p).normalized()); c += dir.back(); a += (X[l[i]] - s.p).cross(X[l[(i + 1) % l.size()]] - s.p); } if (a.norm() > 1e-9) { cand.push_back(a.normalized()); cand.push_back(-a.normalized()); } if (c.norm() > 1e-6) cand.push_back(c.normalized()); }
    Vec3d q = Vec3d::UnitZ(); double bm = 1e9; for (auto& c : cand) { double m = -1; for (auto& d : dir) m = std::max(m, d.dot(c)); if (m < bm) { bm = m; q = c; } }
    if (bm > 0.99999) throw TopoError("Kugelfläche nicht abwickelbar");
    Vec3d e1, e2; frameOf(q, e1, e2); if (!s.concave) std::swap(e1, e2);
    auto map = [&](const Vec3d& x) { Vec3d d = (x - s.p).normalized(); double w = 1 - d.dot(q); return V2(d.dot(e1) / w * s.r, d.dot(e2) / w * s.r); };
    std::vector<V2> P; std::vector<int> gid; std::vector<std::pair<int, int>> cs; WindIndex W; std::vector<Vec3d> rim;
    for (auto& l : cyc) { std::vector<int> id; for (int v : l) { id.push_back((int)P.size()); P.push_back(map(X[v])); gid.push_back(v); rim.push_back(X[v]); } for (size_t k = 0; k < id.size(); k++) { cs.push_back({id[k], id[(k + 1) % id.size()]}); W.e.push_back({P[id[k]], P[id[(k + 1) % id.size()]]}); } }
    W.build(); Vec3d f1, f2; frameOf(-q, f1, f2); std::vector<Vec3d> pts{s.p - q * s.r};
    for (int i = 1; i < N / 2; i++) { double a = i * dt; int n = std::max(6, (int)std::ceil(N * std::sin(a))); for (int k = 0; k < n; k++) { double b = 2 * kPi * (k + 0.5 * (i & 1)) / n; pts.push_back(s.p + s.r * (-q * std::cos(a) + std::sin(a) * (std::cos(b) * f1 + std::sin(b) * f2))); } }
    std::vector<uint8_t> ok(pts.size(), 0); double lim = 0.55 * s.r * dt; 
    parallelFor(pts.size(), 64, [&](size_t i) { Vec3d d = (pts[i] - s.p) / s.r; if (d.dot(q) > 0.9999 || W.wind(map(pts[i])) != 1) return; for (auto& r : rim) if ((r - pts[i]).squaredNorm() < lim * lim) return; ok[i] = 1; });
    for (size_t i = 0; i < pts.size(); i++) if (ok[i]) { gid.push_back(addV(pts[i])); P.push_back(map(pts[i])); }
    Cdt D(P); for (auto& [a, b] : cs) D.constrain(a, b);
    emit(reg, D.inside(), gid);
  }

  void finish(Mesh& out, size_t nv0) {
    out = Mesh(); std::vector<uint8_t> nd; std::vector<int> back;
    size_t w = 0;
    for (size_t i = 0; i < outF.size(); i++) { Vec3i f = outF[i]; for (int k = 0; k < 3; k++) f[k] = find(f[k]); if (f[0] == f[1] || f[1] == f[2] || f[2] == f[0]) continue; outF[w] = f; outT[w++] = outT[i]; }
    outF.resize(w); outT.resize(w);
    splitChords();
    std::vector<int> id(X.size(), -1);
    // freie Punkte neben verschobenen Rändern glätten, falls Dreiecke umklappen
    relaxFree(nv0);
    for (auto& f : outF) for (int k = 0; k < 3; k++) { int& v = f[k]; if (id[v] < 0) { id[v] = (int)out.V.size(); out.V.push_back(X[v].cast<float>()); back.push_back(v); } v = id[v]; }
    out.F.swap(outF); out.tag.swap(outT);
    if (!in.C.empty()) { out.C.resize(out.V.size()); need.assign(out.V.size(), 0); for (size_t i = 0; i < back.size(); i++) if (back[i] < (int)in.V.size()) out.C[i] = in.C[back[i]]; else need[i] = 1; transferColors(in, out, &need); }
    std::string why; if (!isCleanManifold(out, &why)) throw TopoError(why, -1);
  }
  /// Sehnen, die zugleich im Nachbarstück als Kante vorkommen, teilen (sonst nicht-mannigfaltig)
  void splitChords() {
    std::vector<std::pair<uint64_t, int>> e; e.reserve(outF.size() * 3);
    for (size_t i = 0; i < outF.size(); i++) for (int k = 0; k < 3; k++) { int a = outF[i][k], b = outF[i][(k + 1) % 3]; e.push_back({((uint64_t)(uint32_t)std::min(a, b) << 32) | (uint32_t)std::max(a, b), (int)i}); }
    std::sort(e.begin(), e.end());
    for (size_t i = 0; i < e.size();) {
      size_t j = i; while (j < e.size() && e[j].first == e[i].first) j++;
      if (j - i > 2) {
        int a = (int)(e[i].first >> 32), b = (int)(e[i].first & 0xffffffff);
        for (size_t x = i; x < j; x++) for (size_t y = x + 1; y < j; y++) {      // Paar mit gleicher, umgebauter Fläche
          int f = e[x].second, g = e[y].second; if (outT[f] < 0 || outT[f] != outT[g] || !rebuilt.count(outT[f])) continue;
          Vec3d m = 0.5 * (X[a] + X[b]); const Surf& s = surf.at(outT[f]); if (s.k != SK::Plane) m = s.project(m); int v = addV(m);
          for (int q : {f, g}) { Vec3i t0 = outF[q], t1 = t0, t2 = t0; for (int k = 0; k < 3; k++) { if (t0[k] == a) t1[k] = v; if (t0[k] == b) t2[k] = v; } outF[q] = t1; outF.push_back(t2); outT.push_back(outT[q]); }
          x = y = j; }
      }
      i = j;
    }
  }
  void relaxFree(size_t nv0) {
    std::vector<uint8_t> moved(X.size(), 0); bool any = false;
    for (size_t i = 0; i < nv0; i++) if ((X[i] - in.V[i].cast<double>()).squaredNorm() > 1e-10) { moved[i] = 1; any = true; }
    if (!any) return;
    std::vector<int> cand; std::vector<uint8_t> fixedV(X.size(), 0);
    for (size_t i = 0; i < outF.size(); i++) { bool fr = outT[i] < 0 || !snap.count(outT[i]), mv = false; for (int k = 0; k < 3; k++) { int v = outF[i][k]; if (!fr || v >= (int)nv0) fixedV[v] = 1; mv |= moved[v]; } if (mv && fr) cand.push_back((int)i); }
    for (size_t i = 0; i < nv0; i++) if (moved[i]) fixedV[i] = 1;
    for (int it = 0; it < 20; it++) {
      std::set<int> fix;
      for (int i : cand) { const Vec3i& f = outF[i]; if (f[0] >= (int)nv0 || f[1] >= (int)nv0 || f[2] >= (int)nv0) continue; Vec3d a = in.V[f[0]].cast<double>(), n0 = (in.V[f[1]].cast<double>() - a).cross(in.V[f[2]].cast<double>() - a), n1 = (X[f[1]] - X[f[0]]).cross(X[f[2]] - X[f[0]]); if (n1.dot(n0) < 0.1 * n0.squaredNorm()) for (int k = 0; k < 3; k++) if (!fixedV[f[k]]) fix.insert(f[k]); }
      if (fix.empty()) break;
      for (int v : fix) { Vec3d s = Vec3d::Zero(); int n = 0; for (int q = t.off[v]; q < t.off[v + 1]; q++) for (int k = 0; k < 3; k++) { int u = in.F[t.vf[q]][k]; if (u != v) { s += X[u]; n++; } } X[v] = s / n; }
    }
  }
};
}  // namespace

bool circleOf(const Surf& A, const Surf& B, const Vec3d& near, Vec3d& c, Vec3d& n, double& r) {
  try { Curve k = curveOf(A, B, near); if (!k.circle) return false; c = k.base.p; n = k.base.n; r = k.base.r; return true; } catch (TopoError&) { return false; }
}

bool isCleanManifold(const Mesh& m, std::string* why) {
  std::vector<std::pair<uint64_t, int>> e; e.reserve(m.F.size() * 3);
  auto bad = [&](const char* s) { if (why) *why = s; return false; };
  for (auto& f : m.F) for (int k = 0; k < 3; k++) { int a = f[k], b = f[(k + 1) % 3]; if (a == b) return bad("entartetes Dreieck"); e.push_back({((uint64_t)(uint32_t)std::min(a, b) << 32) | (uint32_t)std::max(a, b), a < b ? 1 : -1}); }
  std::sort(e.begin(), e.end());
  for (size_t i = 0; i < e.size();) { size_t j = i; int s = 0; while (j < e.size() && e[j].first == e[i].first) s += e[j++].second; if (j - i > 2 || (j - i == 2 && s)) { return bad("nicht-mannigfaltige Kante"); } i = j; }
  Topo t = buildTopo(m); std::vector<uint8_t> ok(m.V.size(), 1);
  parallelFor(m.V.size(), 1024, [&](size_t v) { int n = t.off[v + 1] - t.off[v]; if (!n) return; int f0 = t.vf[t.off[v]], f = f0, c = 1;
    auto idx = [&](int g) { for (int k = 0; k < 3; k++) if (m.F[g][k] == (int)v) return k; return 0; };
    while (c <= n) { int g = t.ff[f][idx(f)]; if (g < 0 || g == f0) { if (g < 0) { f = f0; while (c <= n) { g = t.ff[f][(idx(f) + 2) % 3]; if (g < 0) break; f = g; c++; } } break; } f = g; c++; }
    if (c != n) ok[v] = 0; });
  for (auto o : ok) if (!o) return bad("nicht-mannigfaltiger Punkt");
  return true;
}

namespace {
struct KdPts {
  const std::vector<Vec3f>& P;
  size_t kdtree_get_point_count() const { return P.size(); }
  float kdtree_get_pt(size_t i, size_t d) const { return P[i][d]; }
  template <class B> bool kdtree_get_bbox(B&) const { return false; }
};
}  // namespace

void transferColors(const Mesh& from, Mesh& to, const std::vector<uint8_t>* need) {
  if (from.C.size() != from.V.size() || from.V.empty()) { to.C.clear(); return; }
  bool any = !need; if (need) for (auto n : *need) any |= n; if (!any) return;
  KdPts ad{from.V};
  nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, KdPts>, KdPts, 3, uint32_t> kd(3, ad, nanoflann::KDTreeSingleIndexAdaptorParams(16));
  to.C.resize(to.V.size());
  parallelFor(to.V.size(), 256, [&](size_t i) { if (need && !(*need)[i]) return; uint32_t id[4]; float d[4]; size_t n = kd.knnSearch(to.V[i].data(), std::min<size_t>(4, from.V.size()), id, d); float s[4] = {0}, W = 0; for (size_t k = 0; k < n; k++) { float w = 1.f / (d[k] + 1e-6f); W += w; for (int c = 0; c < 4; c++) s[c] += w * from.C[id[k]][c]; } for (int c = 0; c < 4; c++) to.C[i][c] = (uint8_t)std::clamp(s[c] / W + 0.5f, 0.f, 255.f); });
}

Mesh rebuild(const Mesh& in, const std::map<int, Surf>& surf, const RebuildSpec& sp, const Progress& p) {
  Builder b(in, surf, sp); Mesh out; b.run(p, out); return out;
}
}  // namespace scany::cad
