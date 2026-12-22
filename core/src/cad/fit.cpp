// Nachbarschaft, analytische Flächen und robuste Ausgleichsrechnung.
#include <Eigen/Dense>
#include <algorithm>
#include <numeric>
#include <unordered_map>
#include "base/parallel.h"
#include "cad/cad_internal.h"

namespace scany::cad {

Topo buildTopo(const Mesh& m) {
  Topo t;
  size_t nv = m.V.size(), nf = m.F.size();
  t.off.assign(nv + 1, 0);
  for (auto& f : m.F) for (int k = 0; k < 3; k++) t.off[f[k] + 1]++;
  for (size_t i = 0; i < nv; i++) t.off[i + 1] += t.off[i];
  t.vf.resize(nf * 3);
  std::vector<int> pos(t.off.begin(), t.off.end() - 1);
  for (size_t i = 0; i < nf; i++) for (int k = 0; k < 3; k++) t.vf[pos[m.F[i][k]]++] = (int)i;
  t.ff.assign(nf, Vec3i(-1, -1, -1));
  parallelFor(nf, 4096, [&](size_t i) {
    for (int k = 0; k < 3; k++) {
      int a = m.F[i][k], b = m.F[i][(k + 1) % 3];
      for (int q = t.off[a]; q < t.off[a + 1]; q++) {
        int g = t.vf[q];
        if (g == (int)i) continue;
        const Vec3i& G = m.F[g];
        if ((G[0] == b && G[1] == a) || (G[1] == b && G[2] == a) || (G[2] == b && G[0] == a)) { t.ff[i][k] = g; break; }
      }
    }
  });
  return t;
}

double medianEdge(const Mesh& m) {
  if (m.F.empty()) return 1;
  std::vector<float> e;
  size_t step = std::max<size_t>(1, m.F.size() / 30000);
  for (size_t i = 0; i < m.F.size(); i += step)
    for (int k = 0; k < 3; k++) e.push_back((m.V[m.F[i][k]] - m.V[m.F[i][(k + 1) % 3]]).norm());
  std::nth_element(e.begin(), e.begin() + e.size() / 2, e.end());
  return std::max(1e-6, (double)e[e.size() / 2]);
}

void cleanMesh(Mesh& m) {
  m.UV.clear(); m.texture.reset();
  size_t nv = m.V.size();
  if (m.N.size() != nv) m.N.clear();
  if (m.C.size() != nv) m.C.clear();
  bool hasTag = m.tag.size() == m.F.size();
  if (!hasTag) m.tag.clear();
  // identische Punkte verschmelzen (STL ohne gemeinsame Eckpunkte)
  struct H { size_t operator()(const std::array<float, 3>& a) const {
    uint32_t b[3]; memcpy(b, a.data(), 12); uint64_t h = 1469598103934665603ull;
    for (uint32_t x : b) h = (h ^ x) * 1099511628211ull;
    return (size_t)(h ^ (h >> 29)); } };
  std::vector<int> map(nv);
  std::iota(map.begin(), map.end(), 0);
  size_t border = 0;
  { Topo t = buildTopo(m); for (auto& f : t.ff) for (int k = 0; k < 3; k++) border += f[k] < 0; }
  if (border > m.F.size() / 4) {
    std::unordered_map<std::array<float, 3>, int, H> seen;
    seen.reserve(nv);
    for (size_t i = 0; i < nv; i++) {
      std::array<float, 3> k{m.V[i].x() + 0.f, m.V[i].y() + 0.f, m.V[i].z() + 0.f};
      map[i] = seen.emplace(k, (int)i).first->second;
    }
  }
  std::vector<Vec3i> F; std::vector<int> tag;
  F.reserve(m.F.size());
  // höchstens zwei gegenläufige Dreiecke je Kante
  std::unordered_map<uint64_t, int> used;
  used.reserve(m.F.size() * 3);
  auto key = [](int a, int b) { return ((uint64_t)(uint32_t)a << 32) | (uint32_t)b; };
  for (size_t i = 0; i < m.F.size(); i++) {
    Vec3i f = m.F[i];
    bool ok = true;
    for (int k = 0; k < 3; k++) { if (f[k] < 0 || f[k] >= (int)nv) { ok = false; break; } f[k] = map[f[k]]; if (!m.V[f[k]].allFinite()) ok = false; }
    if (!ok || f[0] == f[1] || f[1] == f[2] || f[2] == f[0]) continue;
    for (int k = 0; k < 3 && ok; k++) ok = !used.count(key(f[k], f[(k + 1) % 3]));
    if (!ok) continue;
    for (int k = 0; k < 3; k++) used[key(f[k], f[(k + 1) % 3])] = 1;
    F.push_back(f);
    if (hasTag) tag.push_back(m.tag[i]);
  }
  m.F.swap(F); if (hasTag) m.tag.swap(tag);
  // nicht-mannigfaltige Eckpunkte in einzelne Fächer aufteilen
  Topo t = buildTopo(m);
  size_t nv0 = m.V.size();
  std::vector<int> fan;
  std::vector<uint8_t> mark(m.F.size(), 0);
  for (size_t v = 0; v < nv0; v++) {
    int a = t.off[v], b = t.off[v + 1];
    if (b - a < 2) continue;
    int comps = 0;
    for (int q = a; q < b; q++) {
      if (mark[t.vf[q]]) continue;
      fan.assign(1, t.vf[q]); mark[t.vf[q]] = 1;
      for (size_t i = 0; i < fan.size(); i++) {
        int f = fan[i];
        for (int k = 0; k < 3; k++) {
          int x = m.F[f][k], y = m.F[f][(k + 1) % 3], g = t.ff[f][k];
          if ((t.vf[q] >= 0) && g >= 0 && !mark[g] && (x == (int)v || y == (int)v)) { mark[g] = 1; fan.push_back(g); }
        }
      }
      if (comps++) {
        int nn = (int)m.V.size();
        m.V.push_back(m.V[v]);
        if (!m.N.empty()) m.N.push_back(m.N[v]);
        if (!m.C.empty()) m.C.push_back(m.C[v]);
        for (int f : fan) for (int k = 0; k < 3; k++) if (m.F[f][k] == (int)v) m.F[f][k] = -nn - 1;   // erst später gültig
      }
    }
    for (int q = a; q < b; q++) {
      mark[t.vf[q]] = 0;
      for (int k = 0; k < 3; k++) if (m.F[t.vf[q]][k] < 0) m.F[t.vf[q]][k] = -m.F[t.vf[q]][k] - 1;
    }
  }
  // unbenutzte Punkte entfernen
  std::vector<int> id(m.V.size(), -1);
  for (auto& f : m.F) for (int k = 0; k < 3; k++) id[f[k]] = 0;
  int n = 0;
  for (size_t i = 0; i < id.size(); i++) if (id[i] == 0) {
    id[i] = n; m.V[n] = m.V[i]; if (!m.N.empty()) m.N[n] = m.N[i]; if (!m.C.empty()) m.C[n] = m.C[i]; n++;
  }
  m.V.resize(n); if (!m.N.empty()) m.N.resize(n); if (!m.C.empty()) m.C.resize(n);
  for (auto& f : m.F) for (int k = 0; k < 3; k++) f[k] = id[f[k]];
}

// ---- Flächen --------------------------------------------------------------------------------
void frameOf(const Vec3d& n, Vec3d& e1, Vec3d& e2) {
  Vec3d a = std::fabs(n.x()) < 0.8 ? Vec3d::UnitX() : Vec3d::UnitY();
  e1 = (a - n * n.dot(a)).normalized();
  e2 = n.cross(e1);
}
double Surf::dist(const Vec3d& x) const {
  Vec3d d = x - p;
  switch (k) {
    case SK::Plane: return d.dot(n);
    case SK::Cyl: return (d - n * d.dot(n)).norm() - r;
    case SK::Sphere: return d.norm() - r;
    case SK::Cone: { double s = d.dot(n); return ((d - n * s).norm() - r) * std::cos(al) - s * std::sin(al); }
    default: return 0;
  }
}
Vec3d Surf::grad(const Vec3d& x) const {
  Vec3d d = x - p;
  switch (k) {
    case SK::Plane: return n;
    case SK::Cyl: case SK::Cone: {
      Vec3d q = d - n * d.dot(n); double l = q.norm();
      if (l < 1e-12) { Vec3d e2; frameOf(n, q, e2); } else q /= l;
      return k == SK::Cyl ? q : Vec3d(q * std::cos(al) - n * std::sin(al));
    }
    case SK::Sphere: { double l = d.norm(); return l < 1e-12 ? Vec3d(0, 0, 1) : Vec3d(d / l); }
    default: return Vec3d::Zero();
  }
}
Vec3d Surf::project(const Vec3d& x) const { return x - grad(x) * dist(x); }

bool isSurface(const Feature& f) {
  return f.type == Type::Plane || f.type == Type::Bore || f.type == Type::Shaft || f.type == Type::Sphere ||
         f.type == Type::Cone || f.type == Type::Fillet;
}
bool isRound(Type t) { return t == Type::Bore || t == Type::Shaft || t == Type::Cone; }
Surf surfOf(const Feature& f) {
  Surf s;
  s.p = f.p; s.n = f.axis; s.r = f.radius; s.concave = f.concave;
  switch (f.type) {
    case Type::Plane: s.k = SK::Plane; s.concave = false; break;
    case Type::Bore: case Type::Shaft: case Type::Fillet: s.k = SK::Cyl; break;
    case Type::Sphere: s.k = SK::Sphere; break;
    case Type::Cone: s.k = SK::Cone; s.al = rad(f.angle); break;
    default: break;
  }
  return s;
}

// ---- Ausgleich ------------------------------------------------------------------------------
static double madScale(std::vector<double> r) {
  if (r.empty()) return 0;
  for (auto& v : r) v = std::fabs(v);
  std::nth_element(r.begin(), r.begin() + r.size() / 2, r.end());
  return 1.4826 * r[r.size() / 2];
}

bool fitPlane(const FitPts& q, Surf& s, double* rms, bool fixN) {
  size_t n = q.x.size();
  if (n < 3) return false;
  std::vector<double> w = q.w, res(n);
  Vec3d ref = s.k == SK::Plane ? s.n : Vec3d::Zero();
  if (ref.isZero()) for (size_t i = 0; i < n; i++) ref += q.w[i] * q.n[i];
  s.k = SK::Plane;
  if (fixN) ref = s.n;
  double sc = 0;
  for (int it = 0; it < 4; it++) {
    double W = 0; Vec3d c = Vec3d::Zero();
    for (size_t i = 0; i < n; i++) { W += w[i]; c += w[i] * q.x[i]; }
    if (W <= 0) return false;
    c /= W;
    if (!fixN) {
      Mat3d C = Mat3d::Zero();
      for (size_t i = 0; i < n; i++) { Vec3d d = q.x[i] - c; C += w[i] * d * d.transpose(); }
      Eigen::SelfAdjointEigenSolver<Mat3d> es(C);
      s.n = es.eigenvectors().col(0);
      if (s.n.dot(ref) < 0) s.n = -s.n;
    }
    s.p = c;
    for (size_t i = 0; i < n; i++) res[i] = s.dist(q.x[i]);
    sc = std::max(1e-7, madScale(res)) * 4.0;
    for (size_t i = 0; i < n; i++) { double t = res[i] / sc; w[i] = std::fabs(t) < 1 ? q.w[i] * (1 - t * t) * (1 - t * t) : 0; }
  }
  if (rms) { double a = 0, b = 0; for (size_t i = 0; i < n; i++) { a += q.w[i] * res[i] * res[i]; b += q.w[i]; } *rms = std::sqrt(a / std::max(b, 1e-30)); }
  return true;
}

static void meanOf(const FitPts& q, Vec3d& cx, Vec3d& cn, double& W) {
  cx.setZero(); cn.setZero(); W = 0;
  for (size_t i = 0; i < q.x.size(); i++) { W += q.w[i]; cx += q.w[i] * q.x[i]; cn += q.w[i] * q.n[i]; }
  cx /= std::max(W, 1e-30); cn /= std::max(W, 1e-30);
}

bool initCyl(const FitPts& q, Surf& s) {
  if (q.x.size() < 8) return false;
  Mat3d M = Mat3d::Zero();
  for (size_t i = 0; i < q.n.size(); i++) M += q.w[i] * q.n[i] * q.n[i].transpose();
  Eigen::SelfAdjointEigenSolver<Mat3d> es(M);
  Vec3d ax = es.eigenvectors().col(0), cx, cn; double W;
  meanOf(q, cx, cn, W);
  // x = c + r*n in der Ebene senkrecht zur Achse -> r aus Kovarianz
  double sxn = 0, snn = 0;
  for (size_t i = 0; i < q.x.size(); i++) {
    Vec3d dx = q.x[i] - cx, dn = q.n[i] - cn;
    dx -= ax * ax.dot(dx); dn -= ax * ax.dot(dn);
    sxn += q.w[i] * dx.dot(dn); snn += q.w[i] * dn.dot(dn);
  }
  if (snn < 1e-9 * W) return false;
  double r = sxn / snn;     // >0: Normalen zeigen von der Achse weg (Welle)
  if (std::fabs(r) < 1e-3 || std::fabs(r) > 1e4) return false;
  s.k = SK::Cyl; s.n = ax; s.r = std::fabs(r); s.concave = r < 0;
  Vec3d c = cx - r * cn;
  s.p = c + ax * ax.dot(cx - c);
  return true;
}
bool initSphere(const FitPts& q, Surf& s) {
  if (q.x.size() < 8) return false;
  Vec3d cx, cn; double W, sxn = 0, snn = 0;
  meanOf(q, cx, cn, W);
  for (size_t i = 0; i < q.x.size(); i++) {
    Vec3d dn = q.n[i] - cn;
    sxn += q.w[i] * (q.x[i] - cx).dot(dn); snn += q.w[i] * dn.dot(dn);
  }
  if (snn < 1e-9 * W) return false;
  double r = sxn / snn;
  if (std::fabs(r) < 1e-3 || std::fabs(r) > 1e4) return false;
  s.k = SK::Sphere; s.r = std::fabs(r); s.concave = r < 0; s.p = cx - r * cn; s.n = Vec3d::UnitZ();
  return true;
}
bool initCone(const FitPts& q, Surf& s) {
  if (q.x.size() < 12) return false;
  Vec3d cx, cn; double W;
  meanOf(q, cx, cn, W);
  Mat3d M = Mat3d::Zero(), A = Mat3d::Zero(); Vec3d b = Vec3d::Zero();
  for (size_t i = 0; i < q.x.size(); i++) {
    Vec3d dn = q.n[i] - cn;
    M += q.w[i] * dn * dn.transpose();
    A += q.w[i] * q.n[i] * q.n[i].transpose();
    b += q.w[i] * q.n[i] * q.n[i].dot(q.x[i] - cx);
  }
  Eigen::SelfAdjointEigenSolver<Mat3d> es(M);
  Vec3d ax = es.eigenvectors().col(0);
  double sn = ax.dot(cn);                    // n·a = -sin(al) (konvex, Radius wächst entlang a)
  Eigen::FullPivLU<Mat3d> lu(A);
  if (lu.rcond() < 1e-7) return false;
  Vec3d apex = cx + lu.solve(b);
  if (ax.dot(cx - apex) < 0) { ax = -ax; sn = -sn; }
  Vec3d rel = cx - apex;
  bool concave = sn > 0;
  double al = std::asin(std::min(1.0, std::fabs(sn)));
  if (al < rad(0.8) || al > rad(82)) return false;
  double h = rel.dot(ax);
  if (h < 1e-6 || h > 1e4) return false;
  s.k = SK::Cone; s.n = ax; s.al = al; s.p = apex + ax * h; s.r = h * std::tan(al); s.concave = concave;
  return s.r > 1e-3 && s.r < 1e4;
}

bool refine(const FitPts& q, Surf& s, double* rms, bool fixAxis, bool fixCenter) {
  size_t n = q.x.size();
  if (s.k == SK::Plane) return fitPlane(q, s, rms, fixAxis);
  if (n < 8) return false;
  using Mat = Eigen::Matrix<double, 6, 6>; using Vec = Eigen::Matrix<double, 6, 1>;
  std::vector<double> res(n), w(q.w);
  auto eval = [&](const Surf& t, std::vector<double>& r, const std::vector<double>& ww) {
    double e = 0; for (size_t i = 0; i < n; i++) { r[i] = t.dist(q.x[i]); e += ww[i] * r[i] * r[i]; } return e; };
  // Achspunkt auf Schwerpunkthöhe legen (Kondition)
  if (s.k != SK::Sphere) {
    Vec3d cx, cn; double W; meanOf(q, cx, cn, W);
    double t = (cx - s.p).dot(s.n);
    s.p += s.n * t; if (s.k == SK::Cone) s.r += t * std::tan(s.al);
    if (s.k == SK::Cone && s.r <= 0) return false;
  }
  double lam = 1e-4;
  for (int outer = 0; outer < 3; outer++) {
    double e0 = eval(s, res, w);
    if (outer) {
      double sc = std::max(1e-7, madScale(res)) * 4.0;
      for (size_t i = 0; i < n; i++) { double t = res[i] / sc; w[i] = std::fabs(t) < 1 ? q.w[i] * (1 - t * t) * (1 - t * t) : 0; }
      e0 = eval(s, res, w);
    }
    for (int it = 0; it < 25; it++) {
      Vec3d e1, e2; frameOf(s.n, e1, e2);
      Mat H = Mat::Zero(); Vec g = Vec::Zero();
      double ca = std::cos(s.al), sa = std::sin(s.al);
      for (size_t i = 0; i < n; i++) {
        if (w[i] <= 0) continue;
        Vec3d d = q.x[i] - s.p; Vec J = Vec::Zero();
        if (s.k == SK::Sphere) {
          double l = std::max(1e-9, d.norm());
          J[0] = -d.x() / l; J[1] = -d.y() / l; J[2] = -d.z() / l; J[3] = -1;
        } else {
          double t = d.dot(s.n); Vec3d qv = d - s.n * t; double l = std::max(1e-9, qv.norm());
          double u1 = qv.dot(e1) / l, u2 = qv.dot(e2) / l;
          if (s.k == SK::Cyl) { J[0] = -u1; J[1] = -u2; J[2] = -t * u1; J[3] = -t * u2; J[4] = -1; }
          else {
            J[0] = -u1 * ca; J[1] = -u2 * ca;
            J[2] = -t * u1 * ca - d.dot(e1) * sa; J[3] = -t * u2 * ca - d.dot(e2) * sa;
            J[4] = -ca; J[5] = -(l - s.r) * sa - t * ca;
          }
        }
        H += w[i] * J * J.transpose(); g += w[i] * res[i] * J;
      }
      int np = s.k == SK::Sphere ? 4 : s.k == SK::Cyl ? 5 : 6;
      auto lock = [&](int k) { H.row(k).setZero(); H.col(k).setZero(); H(k, k) = 1; g[k] = 0; };
      for (int k = np; k < 6; k++) lock(k);
      if (s.k == SK::Sphere) { if (fixCenter) for (int k = 0; k < 3; k++) lock(k); }
      else { if (fixAxis) { lock(2); lock(3); } if (fixCenter) { lock(0); lock(1); } }
      bool ok = false; double step = 0;
      for (int tr = 0; tr < 8; tr++) {
        Mat A = H; for (int k = 0; k < 6; k++) A(k, k) += lam * std::max(H(k, k), 1e-12);
        Vec x = A.ldlt().solve(-g);
        if (!x.allFinite()) { lam *= 10; continue; }
        Surf t = s;
        if (s.k == SK::Sphere) { t.p += x.head<3>(); t.r += x[3]; }
        else {
          t.p += e1 * x[0] + e2 * x[1]; t.n = (s.n + e1 * x[2] + e2 * x[3]).normalized(); t.r += x[4];
          if (s.k == SK::Cone) t.al += x[5];
        }
        if (t.r <= 0 || (s.k == SK::Cone && (t.al <= rad(0.1) || t.al >= rad(88)))) { lam *= 10; continue; }
        std::vector<double> r2(n);
        double e = eval(t, r2, w);
        if (e <= e0 * (1 + 1e-14)) { step = x.norm(); bool done = e0 - e < 1e-12 * e0 + 1e-300; s = t; res.swap(r2); e0 = e; lam = std::max(1e-9, lam * 0.2); ok = !done; break; }
        lam *= 10;
      }
      if (!ok || step < 1e-10) break;
    }
  }
  if (rms) { double a = 0, b = 0; for (size_t i = 0; i < n; i++) { a += q.w[i] * res[i] * res[i]; b += q.w[i]; } *rms = std::sqrt(a / std::max(b, 1e-30)); }
  return s.p.allFinite() && std::isfinite(s.r) && s.r > 0;
}

bool tangentPair(const Surf& pl, const Surf& cy, double tol) {
  return pl.k == SK::Plane && cy.k == SK::Cyl && std::fabs(pl.n.dot(cy.n)) < 2e-3 && std::fabs(std::fabs(pl.dist(cy.p)) - cy.r) < tol;
}

double solvePoint(const std::vector<Surf>& in, Vec3d& x) {
  std::vector<Surf> s = in;
  // Berührende Paare Ebene/Zylinder: Zylinder durch die Hilfsebene durch die Achse ersetzen (sonst singulär)
  for (auto& c : s) if (c.k == SK::Cyl) for (auto& p : in) if (tangentPair(p, c, 1e-4 + 1e-4 * c.r)) {
    Surf a; a.k = SK::Plane; a.p = c.p; a.n = c.n.cross(p.n).normalized(); c = a; break;
  }
  int m = (int)s.size();
  Vec3d x0 = x;
  for (int it = 0; it < 60; it++) {
    Eigen::MatrixXd J(m, 3); Eigen::VectorXd f(m);
    for (int i = 0; i < m; i++) { f[i] = s[i].dist(x); J.row(i) = s[i].grad(x).transpose(); }
    if (f.cwiseAbs().maxCoeff() < 1e-11) break;
    Eigen::JacobiSVD<Eigen::MatrixXd> sv(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    sv.setThreshold(1e-3);
    Vec3d d = -sv.solve(f);
    double l = d.norm(); if (l > 3) d *= 3 / l;
    x += d;
    if (l < 1e-12) break;
  }
  if (!x.allFinite()) { x = x0; return 1e30; }
  double e = 0; for (auto& t : in) e = std::max(e, std::fabs(t.dist(x)));
  return e;
}
}  // namespace scany::cad
