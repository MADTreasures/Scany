// Zerlegung des Netzes in Flächenstücke mit Randketten; Vermessung der Flächen und abgeleitete Merkmale.
#include <Eigen/Dense>
#include <algorithm>
#include <queue>
#include "base/parallel.h"
#include "cad/cad_internal.h"

namespace scany::cad {

double transitionWidth(double tol, double h) { return std::max({1.7, 4 * tol, 3.5 * h}); }

std::map<int, Surf> surfaces(const Part& part) {
  std::map<int, Surf> s;
  for (auto& f : part.features) if (isSurface(f)) s[f.id] = surfOf(f);
  return s;
}

namespace {
/// Dreiecksfächer um v in Umlaufreihenfolge; closed = innerer Punkt
void fanOf(const Mesh& m, const Topo& t, int v, std::vector<int>& fan, bool& closed) {
  fan.clear(); closed = false;
  if (t.off[v] == t.off[v + 1]) return;
  int f0 = t.vf[t.off[v]], f = f0;
  auto prevOf = [&](int g) { for (int k = 0; k < 3; k++) if (m.F[g][k] == v) return t.ff[g][k]; return -1; };              // über Kante v->nächster
  auto nextOf = [&](int g) { for (int k = 0; k < 3; k++) if (m.F[g][k] == v) return t.ff[g][(k + 2) % 3]; return -1; };    // über Kante vorheriger->v
  for (int i = 0; i < 1000; i++) { int g = prevOf(f); if (g < 0) break; if (g == f0) { closed = true; f = f0; break; } f = g; }
  int s = f;
  for (int i = 0; i < 1000; i++) { fan.push_back(f); f = nextOf(f); if (f < 0 || f == s) break; }
}
void fixPinches(const Mesh& m, const Topo& t, std::vector<int>& lab, const std::vector<uint8_t>& may) {
  std::vector<int> fan; bool closed;
  for (int pass = 0; pass < 6; pass++) {
    size_t ch = 0;
    for (int v = 0; v < (int)m.V.size(); v++) {
      int c = 0;
      for (int q = t.off[v]; q < t.off[v + 1]; q++) for (int k = 0; k < 3; k++) if (m.F[t.vf[q]][k] == v) { int g = t.ff[t.vf[q]][k]; c += g < 0 || lab[g] != lab[t.vf[q]]; }
      if (c < 3) continue;
      fanOf(m, t, v, fan, closed);
      size_t n = fan.size(); if (n < 3) continue;
      struct Run { int l; size_t b, len; bool may; };
      std::vector<Run> R; size_t s0 = 0;
      if (closed) { while (s0 < n && lab[fan[s0]] == lab[fan[(s0 + n - 1) % n]]) s0++; if (s0 == n) continue; }
      for (size_t i = 0; i < n; i++) { int f = fan[(s0 + i) % n]; if (R.empty() || R.back().l != lab[f]) R.push_back({lab[f], i, 0, true}); R.back().len++; R.back().may &= may.empty() || may[f]; }
      for (size_t i = 0; i < R.size(); i++) {
        bool dup = false; for (size_t j = 0; j < R.size(); j++) dup |= j != i && R[j].l == R[i].l;
        if (!dup || !R[i].may) continue;
        bool shortest = true; for (size_t j = 0; j < R.size(); j++) if (j != i && R[j].l == R[i].l && R[j].may && R[j].len < R[i].len) shortest = false;
        if (!shortest) continue;
        int to = R[(i + 1) % R.size()].l == R[i].l || R.size() < 2 ? R[i].l : (closed || i + 1 < R.size() ? R[(i + 1) % R.size()].l : R[i - 1].l);
        if (to == R[i].l) continue;
        for (size_t j = 0; j < R[i].len; j++) lab[fan[(s0 + R[i].b + j) % n]] = to;
        ch++; break;
      }
    }
    if (!ch) break;
  }
}
}  // namespace

std::vector<int> absorbTransitions(const Mesh& m, const Topo& t, const std::vector<int>& tag, double W, double h,
                                   const std::map<int, Surf>& surf, double tol, const std::set<int>* only) {
  size_t nf = m.F.size();
  std::vector<int> lab = tag;
  struct L { int l1 = -9, l2 = -9; float d1 = 1e9f, d2 = 1e9f; };
  std::vector<L> D(nf);
  using Q = std::tuple<float, int, int>;
  std::priority_queue<Q, std::vector<Q>, std::greater<Q>> pq;
  auto cen = [&](int f) { return Vec3f((m.V[m.F[f][0]] + m.V[m.F[f][1]] + m.V[m.F[f][2]]) / 3.f); };
  auto mid = [&](int f, int k) { return Vec3f(0.5f * (m.V[m.F[f][k]] + m.V[m.F[f][(k + 1) % 3]])); };
  auto push = [&](int f, int l, float d) {
    L& e = D[f];
    if (l == e.l1) { if (d >= e.d1) return; e.d1 = d; }
    else if (d < e.d1) { e.l2 = e.l1; e.d2 = e.d1; e.l1 = l; e.d1 = d; }
    else if (l == e.l2) { if (d >= e.d2) return; e.d2 = d; if (e.d2 < e.d1) { std::swap(e.d1, e.d2); std::swap(e.l1, e.l2); } }
    else if (d < e.d2) { e.l2 = l; e.d2 = d; }
    else return;
    pq.push({d, f, l});
  };
  for (size_t f = 0; f < nf; f++) if (tag[f] < 0) for (int k = 0; k < 3; k++) {
    int g = t.ff[f][k];
    if (g < 0) push((int)f, kBorder, (cen((int)f) - mid((int)f, k)).norm());
    else if (tag[g] >= 0) push((int)f, tag[g], (cen((int)f) - mid((int)f, k)).norm());
  }
  while (!pq.empty()) {
    auto [d, f, l] = pq.top(); pq.pop();
    const L& e = D[f];
    if (!((e.l1 == l && e.d1 == d) || (e.l2 == l && e.d2 == d))) continue;
    if (d > W) break;
    for (int k = 0; k < 3; k++) { int g = t.ff[f][k]; if (g < 0 || tag[g] >= 0) continue; Vec3f mm = mid(f, k); push(g, l, d + (cen(f) - mm).norm() + (cen(g) - mm).norm()); }
  }
  auto want = [&](int a, int b) { return !only || only->count(a) || only->count(b); };
  auto near = [&](int f, int l, double lim) { auto it = surf.find(l); return it == surf.end() || std::fabs(it->second.dist(cen(f).cast<double>())) < lim; };
  for (size_t f = 0; f < nf; f++) if (tag[f] < 0) {
    const L& e = D[f];
    if (e.l1 == -9 || e.l2 == -9 || e.d1 + e.d2 > W) continue;
    int l = e.l1 >= 0 ? e.l1 : e.l2;
    if (l < 0 || !want(e.l1, e.l2)) continue;
    if ((e.l1 < 0 || e.l2 < 0) && !near((int)f, l, std::max(3 * tol, 0.5 * h))) continue;   // am offenen Rand nur flache Reste
    lab[f] = l;
  }
  // übrig gebliebene kleine Eckflecken
  std::vector<uint8_t> seen(nf, 0); std::vector<int> st;
  for (size_t f = 0; f < nf; f++) if (lab[f] < 0 && !seen[f]) {
    st.assign(1, (int)f); seen[f] = 1; double mx = 0; bool ok = true, touch = !only;
    for (size_t j = 0; j < st.size(); j++) {
      const L& e = D[st[j]]; if (e.l1 < 0) ok = ok && e.l2 >= 0; 
      mx = std::max(mx, (double)(e.l1 >= 0 ? e.d1 : e.d2));
      if (only) touch = touch || only->count(e.l1) || only->count(e.l2);
      for (int k = 0; k < 3; k++) { int g = t.ff[st[j]][k]; if (g >= 0 && lab[g] < 0 && !seen[g]) { seen[g] = 1; st.push_back(g); } }
    }
    if (!ok || !touch || mx > 0.75 * W || st.size() * h * h * 0.5 > 3 * W * W) continue;
    for (int g : st) { int l = D[g].l1 >= 0 ? D[g].l1 : D[g].l2; if (l >= 0) lab[g] = l; }
  }
  std::vector<uint8_t> may(nf); for (size_t i = 0; i < nf; i++) may[i] = tag[i] < 0;
  fixPinches(m, t, lab, may);
  fixPinches(m, t, lab, {});
  return lab;
}

std::vector<Chain> traceChains(const Mesh& m, const Topo& t, const std::vector<int>& lab) {
  struct E { int v, w, a, b, fa, fb; };
  std::vector<E> es;
  std::vector<int> cnt(m.V.size(), 0);
  for (size_t f = 0; f < m.F.size(); f++) for (int k = 0; k < 3; k++) {
    int g = t.ff[f][k], lb = g < 0 ? kBorder : lab[g], la = lab[f];
    if (la == lb) continue;
    if (la < lb) continue;      // Halbkante auf der Seite mit größerer Kennung zählt
    es.push_back({m.F[f][k], m.F[f][(k + 1) % 3], la, lb, (int)f, g});
    cnt[m.F[f][k]]++; cnt[m.F[f][(k + 1) % 3]]++;
  }
  std::sort(es.begin(), es.end(), [](const E& x, const E& y) { return x.v < y.v; });
  std::vector<int> first(m.V.size(), -1);
  for (int i = (int)es.size() - 1; i >= 0; i--) first[es[i].v] = i;
  // Knoten: nicht genau eine ein- und eine ausgehende Kante desselben Paares
  std::vector<int> inE(m.V.size(), -1);
  for (int i = 0; i < (int)es.size(); i++) inE[es[i].w] = i;
  auto node = [&](int v) { if (cnt[v] != 2 || first[v] < 0 || inE[v] < 0) return true; const E &x = es[first[v]], &y = es[inE[v]]; return x.a != y.a || x.b != y.b; };
  std::vector<uint8_t> used(es.size(), 0);
  std::vector<Chain> out;
  auto walk = [&](int i, bool closed) {
    Chain c; c.a = es[i].a; c.b = es[i].b; c.closed = closed; c.fa = es[i].fa; c.fb = es[i].fb;
    c.v.push_back(es[i].v);
    int s = es[i].v;
    while (true) {
      used[i] = 1; int w = es[i].w;
      if (closed && w == s) break;
      c.v.push_back(w);
      if (!closed && node(w)) break;
      i = first[w];
      if (used[i]) break;
    }
    out.push_back(std::move(c));
  };
  for (int i = 0; i < (int)es.size(); i++) if (!used[i] && node(es[i].v)) walk(i, false);
  for (int i = 0; i < (int)es.size(); i++) if (!used[i]) walk(i, true);
  return out;
}

// ---- Vermessung -----------------------------------------------------------------------------
void measureFeature(const Mesh& m, const std::vector<int>& faces, Feature& f, double noise) {
  Surf s = surfOf(f);
  double A = 0, e = 0, W = 0; Vec3d c = Vec3d::Zero();
  std::vector<double> dv, sv; dv.reserve(faces.size()); sv.reserve(faces.size() * 3);
  Vec3d e1, e2; frameOf(s.n, e1, e2);
  std::vector<double> bin(72, 0.0);
  bool rot = s.k == SK::Cyl || s.k == SK::Cone;
  for (int i : faces) {
    Vec3d p[3]; for (int k = 0; k < 3; k++) p[k] = m.V[m.F[i][k]].cast<double>();
    double a = 0.5 * (p[1] - p[0]).cross(p[2] - p[0]).norm(); Vec3d q = (p[0] + p[1] + p[2]) / 3;
    A += a; c += a * q;
    for (int k = 0; k < 3; k++) { double d = s.dist(p[k]); e += a * d * d; W += a; dv.push_back(std::fabs(d)); if (rot) sv.push_back((p[k] - s.p).dot(s.n)); }
    if (rot) {
      double t0 = 1e9, t1 = -1e9, ref = std::atan2((q - s.p).dot(e2), (q - s.p).dot(e1));
      for (int k = 0; k < 3; k++) { double t = std::remainder(std::atan2((p[k] - s.p).dot(e2), (p[k] - s.p).dot(e1)) - ref, 2 * kPi); t0 = std::min(t0, t); t1 = std::max(t1, t); }
      int b0 = (int)std::floor((ref + t0 + kPi) / (2 * kPi) * 72 + 0.3), b1 = (int)std::floor((ref + t1 + kPi) / (2 * kPi) * 72 - 0.3);
      if (b1 - b0 < 40) for (int b = b0; b <= std::max(b0, b1); b++) bin[((b % 72) + 72) % 72] += a;
    }
  }
  if (faces.empty()) { f.area = 0; return; }
  f.area = A; f.rms = std::sqrt(e / std::max(W, 1e-30));
  f.maxDev = 0; for (double d : dv) f.maxDev = std::max(f.maxDev, d);
  c /= std::max(A, 1e-30);
  if (s.k == SK::Plane) f.p = s.project(c);
  if (rot) {
    int n = 0; for (double b : bin) n += b > 0.05 * A / 72;
    f.coverage = n * 5.0;
    double lo, hi;
    if (f.exact) { lo = *std::min_element(sv.begin(), sv.end()); hi = *std::max_element(sv.begin(), sv.end()); }
    else {
      size_t k = sv.size() / 50;
      std::nth_element(sv.begin(), sv.begin() + k, sv.end()); lo = sv[k];
      std::nth_element(sv.begin(), sv.end() - 1 - k, sv.end()); hi = sv[sv.size() - 1 - k];
    }
    f.p = s.p + s.n * lo; f.length = hi - lo;
    if (s.k == SK::Cone) f.radius = std::max(0.0, s.r + lo * std::tan(s.al));
  }
  if (s.k == SK::Sphere) { f.coverage = std::min(360.0, 360 * A / (4 * kPi * s.r * s.r)); }
}

namespace {
/// Offene/geschlossene Enden: mittlerer Achsabstand der Umgebung jenseits des Endes (<r: Boden/Deckel). -1 = offener Rand
double endRatio(const Mesh& m, const Topo& t, const std::vector<int>& lab, const Feature& f, const std::vector<int>& faces, double s0, double h) {
  Surf s = surfOf(f); double D = std::max(0.8, 0.35 * f.radius) + 2 * h, band = std::max(3 * h, 0.2 * f.length);
  std::vector<std::pair<int, float>> st; std::set<int> seen;
  auto cen = [&](int i) { return Vec3d((m.V[m.F[i][0]] + m.V[m.F[i][1]] + m.V[m.F[i][2]]).cast<double>() / 3); };
  for (int i : faces) if (std::fabs((cen(i) - f.p).dot(f.axis) - s0) < band) for (int k = 0; k < 3; k++) { int g = t.ff[i][k]; if (g >= 0 && lab[g] != f.id && seen.insert(g).second) st.push_back({g, 0.f}); }
  double a = 0, w = 0;
  for (size_t j = 0; j < st.size() && st.size() < 200000; j++) {
    auto [i, d] = st[j]; Vec3d c = cen(i);
    Vec3d q = c - f.p; double sc = q.dot(f.axis); double r = (q - f.axis * sc).norm();
    double ref = s.k == SK::Cone ? s.r + sc * std::tan(s.al) : s.r;
    double ar = (m.V[m.F[i][1]] - m.V[m.F[i][0]]).cross(m.V[m.F[i][2]] - m.V[m.F[i][0]]).norm();
    a += ar * (r / std::max(ref, 1e-6)); w += ar;
    for (int k = 0; k < 3; k++) { int g = t.ff[i][k]; if (g < 0 || lab[g] == f.id || seen.count(g)) continue; float nd = d + (float)(cen(g) - c).norm(); if (nd > D) continue; seen.insert(g); st.push_back({g, nd}); }
  }
  return w > 0 ? a / w : -1;
}
struct Loop { std::vector<std::pair<const Chain*, bool>> c; };   // bool: umgekehrt durchlaufen
std::vector<Loop> loopsOf(const std::vector<Chain>& ch, int id) {
  std::vector<Loop> out; std::vector<std::pair<const Chain*, bool>> open; std::vector<uint8_t> used;
  for (auto& c : ch) { bool A = c.a == id, B = c.b == id; if (!A && !B) continue; if (c.closed) out.push_back({{{&c, B}}}); else open.push_back({&c, B}); }
  used.assign(open.size(), 0);
  auto s = [](const std::pair<const Chain*, bool>& e) { return e.second ? e.first->v.back() : e.first->v.front(); };
  auto t = [](const std::pair<const Chain*, bool>& e) { return e.second ? e.first->v.front() : e.first->v.back(); };
  for (size_t i = 0; i < open.size(); i++) if (!used[i]) {
    Loop l; l.c.push_back(open[i]); used[i] = 1;
    while (t(l.c.back()) != s(l.c.front())) {
      size_t j = 0; for (; j < open.size(); j++) if (!used[j] && s(open[j]) == t(l.c.back())) break;
      if (j == open.size()) break;
      used[j] = 1; l.c.push_back(open[j]);
    }
    if (t(l.c.back()) == s(l.c.front())) out.push_back(std::move(l));
  }
  return out;
}
}  // namespace

void updateFeatures(Part& part, bool measure) {
  Mesh& m = part.mesh;
  Topo t = buildTopo(m); double h = medianEdge(m);
  auto surf = surfaces(part);
  std::vector<int> lab = absorbTransitions(m, t, m.tag, transitionWidth(part.tolerance, h), h, surf, part.tolerance);
  std::vector<Chain> ch = traceChains(m, t, lab);
  std::map<int, std::vector<int>> rf;
  for (size_t i = 0; i < m.F.size(); i++) if (m.tag[i] >= 0) rf[m.tag[i]].push_back((int)i);
  std::map<int, std::set<int>> nb;
  auto len = [&](const Chain& c) { double l = 0; for (size_t i = 0; i + 1 < c.v.size(); i++) l += (m.V[c.v[i]] - m.V[c.v[i + 1]]).norm(); return l; };
  for (auto& c : ch) if (c.a >= 0 && c.b >= 0 && len(c) > 1.5 * std::min(h, 0.5)) { nb[c.a].insert(c.b); nb[c.b].insert(c.a); }
  for (auto& f : part.features) if (isSurface(f)) {
    f.neighbors.assign(nb[f.id].begin(), nb[f.id].end());
    auto it = rf.find(f.id);
    static const std::vector<int> none;
    const std::vector<int>& faces = it == rf.end() ? none : it->second;
    if (!measure && !f.exact) continue;
    if (faces.empty()) { f.area = 0; continue; }
    measureFeature(m, faces, f, part.noise);
    if (f.type == Type::Bore || f.type == Type::Shaft || f.type == Type::Cone) {
      double r0 = endRatio(m, t, m.tag, f, faces, 0, h), r1 = endRatio(m, t, m.tag, f, faces, f.length, h);
      bool c0 = r0 >= 0 && r0 < 0.97, c1 = r1 >= 0 && r1 < 0.97;      // geschlossenes Ende (Boden bzw. Stirnfläche)
      if (f.type == Type::Bore) f.through = !c0 && !c1;
      bool flip = f.type != Type::Cone && c0 && !c1;
      if (flip) { f.p += f.axis * f.length; f.axis = -f.axis; }
      // Ende exakt auf angrenzende senkrechte Ebenen legen
      if (f.type != Type::Cone) {
        double lo = 0, hi = f.length; double d0 = std::max(1.5, 4 * h), d1 = d0;
        for (int n : f.neighbors) { const Feature* g = part.find(n); if (!g || g->type != Type::Plane) continue; double c = g->axis.dot(f.axis); if (std::fabs(c) < 0.97) continue;
          double s = (g->p - f.p).dot(g->axis) / c;
          if (std::fabs(s) < d0) { d0 = std::fabs(s); lo = s; } else if (std::fabs(s - f.length) < d1) { d1 = std::fabs(s - f.length); hi = s; } }
        if (hi > lo) { f.p += f.axis * lo; f.length = hi - lo; }
      }
    }
    if (f.type == Type::Fillet) f.angle = f.exact && part.find(f.a) && part.find(f.b) ? deg(std::acos(std::clamp(part.find(f.a)->axis.dot(part.find(f.b)->axis), -1.0, 1.0))) : f.coverage;
  }
  // ---- abgeleitete Merkmale ----
  std::vector<Feature> der;
  surf = surfaces(part);
  std::vector<std::vector<int>> nodeSurf;
  auto labelsAt = [&](int v) { std::set<int> s; for (int q = t.off[v]; q < t.off[v + 1]; q++) if (lab[t.vf[q]] >= 0) s.insert(lab[t.vf[q]]); return s; };
  double tolR = std::max(part.tolerance, 0.02);
  std::map<const Chain*, int> dummy;
  for (auto& c : ch) {
    if (c.a < 0 || c.b < 0 || c.closed) continue;
    const Feature *fa = part.find(c.a), *fb = part.find(c.b);
    if (!fa || !fb || fa->type != Type::Plane || fb->type != Type::Plane) continue;
    Vec3d d = fa->axis.cross(fb->axis); if (d.norm() < std::sin(rad(4))) continue;
    d.normalize();
    Vec3d e[2];
    for (int k = 0; k < 2; k++) {
      int v = k ? c.v.back() : c.v.front(); Vec3d x0 = m.V[v].cast<double>(); e[k] = x0;
      std::vector<Surf> s{surf[c.a], surf[c.b]}; solvePoint(s, e[k]);
      Vec3d y = e[k]; for (int l : labelsAt(v)) if (l != c.a && l != c.b && s.size() < 3) s.push_back(surf[l]);
      if (s.size() == 3 && solvePoint(s, y) < 1e-4 && (y - x0).norm() < 2.5 + 3 * h) e[k] = y;
    }
    Vec3d dir = (m.V[c.v.back()] - m.V[c.v.front()]).cast<double>(); double L = (e[1] - e[0]).norm();
    if (L < std::max(0.5, 1.5 * h) || (e[1] - e[0]).dot(dir) <= 0) continue;
    Feature f; f.type = Type::Edge; f.a = c.a; f.b = c.b; f.p = e[0]; f.axis = (e[1] - e[0]) / L; f.length = L;
    f.angle = 180 - deg(std::acos(std::clamp(fa->axis.dot(fb->axis), -1.0, 1.0)));
    f.concave = fa->axis.cross(f.axis).dot(fb->axis) > 0;
    f.exact = fa->exact && fb->exact; f.rms = std::max(fa->rms, fb->rms); f.confidence = std::min(fa->confidence, fb->confidence);
    der.push_back(f);
  }
  for (auto& pf : part.features) if (pf.type == Type::Plane) {
    Surf pl = surf[pf.id]; Vec3d e1, e2; frameOf(pl.n, e1, e2);
    for (auto& lp : loopsOf(ch, pf.id)) {
      // Fläche mit Vorzeichen: <0 -> innere Kontur (Loch)
      double A2 = 0; std::vector<Vec3d> pts;
      for (auto& [c, rev] : lp.c) { size_t n = c->v.size(); for (size_t i = 0; i + (c->closed ? 0 : 1) < n; i++) pts.push_back(m.V[c->v[rev ? n - 1 - i : i]].cast<double>()); }
      for (size_t i = 0; i < pts.size(); i++) { Vec3d x = pts[i] - pl.p, y = pts[(i + 1) % pts.size()] - pl.p; A2 += x.dot(e1) * y.dot(e2) - x.dot(e2) * y.dot(e1); }
      bool inner = A2 < 0;
      std::vector<int> seq; std::vector<const Chain*> sc;
      for (auto& [c, rev] : lp.c) { int o = c->a == pf.id ? c->b : c->a; if (seq.empty() || seq.back() != o) { seq.push_back(o); sc.push_back(c); } }
      if (seq.size() > 1 && seq.front() == seq.back()) { seq.pop_back(); }
      auto base = [&](Type ty) { Feature f; f.type = ty; f.a = pf.id; f.axis = pl.n; f.exact = pf.exact; f.confidence = pf.confidence; f.rms = pf.rms; f.maxDev = pf.maxDev; return f; };
      if (seq.size() == 1) {      // ganze Kontur an einer Fläche -> Kreis?
        const Feature* g = part.find(seq[0]);
        Feature f = base(Type::Circle); f.coverage = 360; f.concave = inner;
        if (g && (g->type == Type::Bore || g->type == Type::Shaft || g->type == Type::Cone) && std::fabs(g->axis.dot(pl.n)) > std::cos(rad(4))) {
          double s = (pl.p - g->p).dot(pl.n) / g->axis.dot(pl.n); f.p = g->p + g->axis * s; f.b = g->id;
          f.radius = g->type == Type::Cone ? g->radius + s * std::tan(rad(g->angle)) : g->radius;
          f.exact = pf.exact && g->exact; f.rms = g->rms; f.maxDev = g->maxDev; f.area = kPi * f.radius * f.radius;
          if (f.radius > 0) der.push_back(f);
        } else if (g && g->type == Type::Sphere) {
          double d = pl.dist(g->p); if (std::fabs(d) < g->radius) { f.p = g->p - pl.n * d; f.radius = std::sqrt(g->radius * g->radius - d * d); f.b = g->id; f.exact = pf.exact && g->exact; f.rms = g->rms; f.area = kPi * f.radius * f.radius; der.push_back(f); }
        } else if (!g && pts.size() >= 12) {
          Eigen::Matrix3d M = Eigen::Matrix3d::Zero(); Vec3d B = Vec3d::Zero();
          for (auto& x : pts) { Vec3d J((x - pl.p).dot(e1), (x - pl.p).dot(e2), 1); double z = J[0] * J[0] + J[1] * J[1]; M += J * J.transpose(); B += z * J; }
          Vec3d s = M.ldlt().solve(B); double cx = s[0] / 2, cy = s[1] / 2, r = std::sqrt(std::max(0.0, s[2] + cx * cx + cy * cy)), e = 0, mx = 0;
          for (auto& x : pts) { double d = std::hypot((x - pl.p).dot(e1) - cx, (x - pl.p).dot(e2) - cy) - r; e += d * d; mx = std::max(mx, std::fabs(d)); }
          e = std::sqrt(e / pts.size());
          if (r > 0.5 && e < std::max(1.5 * tolR, 0.02 * r) && e < 0.05 * r) { f.p = pl.p + e1 * cx + e2 * cy; f.radius = r; f.rms = e; f.maxDev = mx; f.exact = false; f.area = kPi * r * r; f.confidence *= (float)std::clamp(1 - e / (0.1 * r), 0.2, 1.0); der.push_back(f); }
        }
        continue;
      }
      std::vector<int> planes, cyls; bool other = false;
      for (int s : seq) { const Feature* g = part.find(s); if (!g) other = true; else if (g->type == Type::Plane) planes.push_back(s); else if (g->type == Type::Bore || g->type == Type::Shaft) cyls.push_back(s); else if (g->type != Type::Fillet) other = true; }
      if (other) continue;
      auto edgeConcave = [&](int w) { for (auto& c : ch) if ((c.a == pf.id && c.b == w) || (c.b == pf.id && c.a == w)) { Vec3d d = (m.V[c.v.back()] - m.V[c.v.front()]).cast<double>(); if (c.b == pf.id) d = -d; return pl.n.cross(d).dot(part.find(w)->axis) > 0; } return false; };
      if (planes.size() == 4 && cyls.empty() && std::set<int>(planes.begin(), planes.end()).size() == 4) {
        const Feature* w[4]; for (int i = 0; i < 4; i++) w[i] = part.find(planes[i]);
        bool ok = true;
        for (int i = 0; i < 4; i++) ok = ok && std::fabs(w[i]->axis.dot(w[(i + 1) % 4]->axis)) < std::sin(rad(3)) && std::fabs(w[i]->axis.dot(pl.n)) < std::sin(rad(3));
        ok = ok && w[0]->axis.dot(w[2]->axis) < -0.99 && w[1]->axis.dot(w[3]->axis) < -0.99;
        if (ok) {
          Feature f = base(Type::Rectangle);
          double d0 = std::fabs((w[0]->p - w[2]->p).dot(w[0]->axis)), d1 = std::fabs((w[1]->p - w[3]->p).dot(w[1]->axis));
          Vec3d x = pl.p; 
          for (int k = 0; k < 2; k++) { Vec3d n = w[k]->axis; double a = (w[k]->p - x).dot(n), b = (w[k + 2]->p - x).dot(n); x += n * 0.5 * (a + b); }
          f.p = pl.project(x);
          Vec3d ua = pl.n.cross(w[0]->axis).normalized(), ub = pl.n.cross(w[1]->axis).normalized();
          if (d1 >= d0) { f.length = d1; f.width = d0; f.u = ua; } else { f.length = d0; f.width = d1; f.u = ub; }
          bool ec = edgeConcave(planes[0]); f.concave = inner != ec; f.neighbors = planes; f.b = planes[0]; f.area = d0 * d1;
          f.exact = pf.exact; for (auto* q : w) { f.exact = f.exact && q->exact; f.confidence = std::min(f.confidence, q->confidence); }
          der.push_back(f);
        }
      } else if (planes.size() == 2 && cyls.size() == 2 && seq.size() == 4) {
        const Feature *p0 = part.find(planes[0]), *p1 = part.find(planes[1]), *c0 = part.find(cyls[0]), *c1 = part.find(cyls[1]);
        double w = std::fabs((p0->p - p1->p).dot(p0->axis));
        if (p0->axis.dot(p1->axis) < -0.99 && c0->type == c1->type && std::fabs(c0->radius - c1->radius) < std::max(3 * tolR, 0.08 * c0->radius) && std::fabs(c0->radius * 2 - w) < std::max(4 * tolR, 0.12 * w) && std::fabs(c0->axis.dot(pl.n)) > 0.99) {
          Feature f = base(Type::Slot);
          Vec3d a = c0->p + c0->axis * ((pl.p - c0->p).dot(pl.n) / c0->axis.dot(pl.n)), b = c1->p + c1->axis * ((pl.p - c1->p).dot(pl.n) / c1->axis.dot(pl.n));
          f.p = 0.5 * (a + b); f.u = (b - a).normalized(); f.width = w; f.radius = w / 2; Vec3d dc = c1->p - c0->p; dc -= c0->axis * dc.dot(c0->axis); f.length = dc.norm() + c0->radius + c1->radius;
          f.concave = c0->concave; f.neighbors = {planes[0], cyls[0], planes[1], cyls[1]}; f.b = cyls[0]; f.area = (b - a).norm() * w + kPi * w * w / 4;
          f.exact = pf.exact && p0->exact && p1->exact && c0->exact && c1->exact; f.confidence = std::min({f.confidence, c0->confidence, c1->confidence});
          der.push_back(f);
        }
      }
    }
  }
  // stabile ids: alte abgeleitete Merkmale gleicher Art und Nachbarn wiederverwenden
  std::vector<Feature> old, keep; int next = 0;
  for (auto& f : part.features) { next = std::max(next, f.id + 1); if (isSurface(f)) keep.push_back(f); else old.push_back(f); }
  std::vector<uint8_t> used(old.size(), 0);
  for (auto& f : der) {
    int best = -1; double bd = 1e300;
    for (size_t i = 0; i < old.size(); i++) if (!used[i] && old[i].type == f.type && std::minmax(old[i].a, old[i].b) == std::minmax(f.a, f.b)) { double d = (old[i].p - f.p).norm(); if (d < bd) { bd = d; best = (int)i; } }
    if (best >= 0) { used[best] = 1; f.id = old[best].id; }
  }
  for (auto& f : der) { if (f.id < 0) f.id = next++; keep.push_back(f); }
  part.features.swap(keep);
}
}  // namespace scany::cad
