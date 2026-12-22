// Segmentierung des Netzes in analytische Flächen: kantenerhaltende Normalenfilterung, Keime aus glatten Bereichen,
// wechselweises Wachsen/Ausgleichen im Wettbewerb Ebene/Zylinder/Kugel/Kegel, Zusammenfassen, Randzuordnung.
#include <Eigen/Dense>
#include <algorithm>
#include <atomic>
#include <numeric>
#include <unordered_map>
#include "base/log.h"
#include "base/parallel.h"
#include "cad/cad_internal.h"

namespace scany::cad {
namespace {

struct Cand { Surf s; std::vector<int> faces; double area = 0, rms = 0; };

struct Seg {
  const Mesh& m;
  Topo t;
  size_t nf;
  std::vector<Vec3f> fn, fc;      // gefilterte Normale, Schwerpunkt
  std::vector<float> fa;
  std::vector<int> lab, stamp, vstamp;
  int cur = 0, vcur = 0;
  double h = 1, sigma = 0, tol = 0.1, angTol = rad(18), diag = 1;
  std::vector<int> buf;

  explicit Seg(const Mesh& mm) : m(mm), t(buildTopo(mm)), nf(mm.F.size()) {
    fn.resize(nf); fc.resize(nf); fa.resize(nf); lab.assign(nf, -1); stamp.assign(nf, 0); vstamp.assign(m.V.size(), 0);
    parallelFor(nf, 4096, [&](size_t i) {
      const Vec3f &a = m.V[m.F[i][0]], &b = m.V[m.F[i][1]], &c = m.V[m.F[i][2]];
      Vec3f n = (b - a).cross(c - a); float l = n.norm();
      fa[i] = 0.5f * l; fn[i] = l > 0 ? Vec3f(n / l) : Vec3f(0, 0, 0); fc[i] = (a + b + c) / 3.f;
    });
    h = medianEdge(m);
    diag = bboxOf(m.V).diag();
  }
  double adjAngle() const {      // Median des Winkels zwischen Nachbardreiecken
    std::vector<float> a; size_t st = std::max<size_t>(1, nf / 20000);
    for (size_t i = 0; i < nf; i += st) for (int k = 0; k < 3; k++) if (t.ff[i][k] >= 0) a.push_back(std::acos(std::clamp(fn[i].dot(fn[t.ff[i][k]]), -1.f, 1.f)));
    if (a.empty()) return 0;
    std::nth_element(a.begin(), a.begin() + a.size() / 2, a.end());
    return a[a.size() / 2];
  }
  void filterNormals() {
    double a = adjAngle();
    int its = a < rad(2) ? 1 : a < rad(6) ? 4 : a < rad(12) ? 7 : 10;
    std::vector<Vec3f> g(nf);
    for (int it = 0; it < its; it++) {
      double sr = a < rad(6) ? 0.3 : it == 0 ? 0.8 : it < 3 ? 0.5 : 0.35;
      float ks = (float)(1 / (2 * sr * sr));
      parallelFor(nf, 2048, [&](size_t i) {
        Vec3f s = fa[i] * fn[i];
        for (int k = 0; k < 3; k++) for (int q = t.off[m.F[i][k]]; q < t.off[m.F[i][k] + 1]; q++) {
          int j = t.vf[q]; if (j == (int)i) continue;
          float d2 = 2 - 2 * fn[i].dot(fn[j]);
          s += fa[j] * std::exp(-d2 * ks) * fn[j];
        }
        float l = s.norm(); g[i] = l > 0 ? Vec3f(s / l) : fn[i];
      });
      fn.swap(g);
    }
  }
  /// Rauschen: Reststreuung gegen lokale quadratische Fläche
  double estimateNoise() {
    size_t nv = m.V.size(); size_t st = std::max<size_t>(1, nv / 3000);
    std::vector<double> r((nv + st - 1) / st, -1);
    parallelRange(r.size(), 32, [&](size_t a, size_t b) {
      std::vector<int> pts; std::vector<Vec3d> q;
      for (size_t s = a; s < b; s++) {
        int v0 = (int)(s * st);
        if (t.off[v0 + 1] == t.off[v0]) continue;
        pts.assign(1, v0); double R = 3.2 * h;
        Vec3f nn = Vec3f::Zero();
        for (int qn = t.off[v0]; qn < t.off[v0 + 1]; qn++) nn += fn[t.vf[qn]];
        for (size_t i = 0; i < pts.size() && pts.size() < 90; i++)
          for (int qn = t.off[pts[i]]; qn < t.off[pts[i] + 1]; qn++) for (int k = 0; k < 3; k++) {
            int u = m.F[t.vf[qn]][k];
            if ((m.V[u] - m.V[v0]).norm() < R && std::find(pts.begin(), pts.end(), u) == pts.end()) pts.push_back(u);
          }
        if (pts.size() < 14 || nn.norm() < 1e-6) continue;
        Vec3d n = nn.cast<double>().normalized(), e1, e2; frameOf(n, e1, e2);
        Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero(); Eigen::Matrix<double, 6, 1> B = Eigen::Matrix<double, 6, 1>::Zero(); double zz = 0;
        for (int u : pts) {
          Vec3d d = (m.V[u] - m.V[v0]).cast<double>() / h; double x = d.dot(e1), y = d.dot(e2), z = d.dot(n);
          Eigen::Matrix<double, 6, 1> J; J << 1, x, y, x * x, x * y, y * y;
          A += J * J.transpose(); B += z * J; zz += z * z;
        }
        Eigen::Matrix<double, 6, 1> c = A.ldlt().solve(B);
        double e = std::max(0.0, zz - c.dot(B));
        r[s] = std::sqrt(e / (pts.size() - 6.0)) * h;
      }
    });
    r.erase(std::remove_if(r.begin(), r.end(), [](double x) { return !(x >= 0); }), r.end());
    if (r.empty()) return 0;
    std::nth_element(r.begin(), r.begin() + r.size() * 2 / 5, r.end());
    return r[r.size() * 2 / 5];
  }
  void patch(int seed, double R, std::vector<int>& out) {
    out.assign(1, seed); stamp[seed] = ++cur;
    float R2 = (float)(R * R), ca = (float)std::cos(rad(50));
    for (size_t i = 0; i < out.size(); i++) for (int k = 0; k < 3; k++) {
      int g = t.ff[out[i]][k];
      if (g < 0 || stamp[g] == cur || lab[g] != -1) continue;
      if ((fc[g] - fc[seed]).squaredNorm() > R2 || fn[g].dot(fn[out[i]]) < ca) continue;
      stamp[g] = cur; out.push_back(g);
    }
  }
  bool fits(int f, const Surf& s, double td, double ca) const {
    Vec3d x = fc[f].cast<double>();
    return std::fabs(s.dist(x)) < td && s.normal(x).dot(fn[f].cast<double>()) > ca;
  }
  /// Wachsen ab start; any = auch bereits vergebene Dreiecke. false wenn Flächengrenze maxArea erreicht (dann unvollständig)
  bool grow(const std::vector<int>& start, const Surf& s, double td, double ta, double maxArea, bool any, std::vector<int>& out, double& area) {
    out.clear(); area = 0; cur++;
    double ca = std::cos(ta);
    size_t step = std::max<size_t>(1, start.size() / 64);
    // Start am zusammenhängenden Kern: nur ausgewählte Startdreiecke
    for (size_t i = 0; i < start.size(); i += step) { int f = start[i]; if (stamp[f] != cur && (any || lab[f] == -1) && fits(f, s, td, ca)) { stamp[f] = cur; out.push_back(f); area += fa[f]; } }
    for (size_t i = 0; i < out.size(); i++) {
      if (area > maxArea) return false;
      for (int k = 0; k < 3; k++) {
        int g = t.ff[out[i]][k];
        if (g < 0 || stamp[g] == cur || (!any && lab[g] != -1)) continue;
        stamp[g] = cur;
        if (!fits(g, s, td, ca)) continue;
        out.push_back(g); area += fa[g];
      }
    }
    return true;
  }
  void points(const std::vector<int>& faces, FitPts& q, size_t maxF) {
    q.x.clear(); q.n.clear(); q.w.clear(); vcur++;
    size_t st = std::max<size_t>(1, faces.size() / maxF);
    for (size_t i = 0; i < faces.size(); i += st) { int f = faces[i]; for (int k = 0; k < 3; k++) {
      int v = m.F[f][k]; if (vstamp[v] == vcur) continue;
      vstamp[v] = vcur; q.x.push_back(m.V[v].cast<double>()); q.n.push_back(fn[f].cast<double>()); q.w.push_back(1);
    } }
  }
  double areaOf(const std::vector<int>& f) const { double a = 0; for (int i : f) a += fa[i]; return a; }

  bool growRefine(const std::vector<int>& start, const Surf& s0, Cand& c) {
    Surf s = s0; std::vector<int> cur2 = start, g; double a0 = std::max(areaOf(start), 1e-12), a = 0; FitPts q;
    double first = a0;
    for (int it = 0; it < 16; it++) {
      double td = it < 2 ? tol * 1.5 : tol;
      bool full = grow(cur2, s, td, angTol, std::max(a0 * 3, 30 * h * h), false, g, a);
      if (g.size() < 6 || a < 0.35 * first) return false;
      points(g, q, 2500);
      double rms = 0; Surf s2 = s;
      if (!refine(q, s2, &rms)) return false;
      if (s2.k != SK::Plane && s2.r > 3 * diag) return false;
      s = s2; c.rms = rms;
      bool conv = full && std::fabs(a - a0) < 0.015 * a0 && it >= 2;
      a0 = a; cur2.swap(g);
      if (conv) break;
    }
    bool full = grow(cur2, s, tol, angTol, 1e300, false, g, a);
    if (!full || g.size() < 6) return false;
    c.s = s; c.faces.swap(g); c.area = a;
    return true;
  }
  /// Kern vorhanden? (Streifen, die schmaler als ca. 4 Dreiecke sind, sind Übergänge)
  size_t coreCount(const std::vector<int>& faces) {
    int c = ++cur;
    for (int f : faces) stamp[f] = c;
    size_t n = 0;
    for (int f : faces) {
      bool in = true;
      for (int k = 0; k < 3 && in; k++) for (int q = t.off[m.F[f][k]]; q < t.off[m.F[f][k] + 1] && in; q++) in = stamp[t.vf[q]] == c;
      n += in;
    }
    return n;
  }
};

double coverageOf(const Surf& s, const std::vector<Vec3f>& fc, const std::vector<float>& fa, const std::vector<int>& faces) {
  Vec3d e1, e2; frameOf(s.n, e1, e2);
  double bin[72] = {0}, tot = 0;
  for (int f : faces) { Vec3d d = fc[f].cast<double>() - s.p; double a = std::atan2(d.dot(e2), d.dot(e1)); int b = std::clamp((int)((a + kPi) / (2 * kPi) * 72), 0, 71); bin[b] += fa[f]; tot += fa[f]; }
  int n = 0; for (double b : bin) n += b > 0.1 * tot / 72;
  return n * 5.0;
}
/// Größte Winkellücke um die Achse (Grad)
double maxGap(const Surf& s, const std::vector<Vec3f>& fc, const std::vector<int>& faces) {
  Vec3d e1, e2; frameOf(s.n, e1, e2); std::vector<double> a; for (int f : faces) { Vec3d d = fc[f].cast<double>() - s.p; a.push_back(std::atan2(d.dot(e2), d.dot(e1))); }
  if (a.empty()) return 360; std::sort(a.begin(), a.end()); double g = a[0] + 2 * kPi - a.back(); for (size_t i = 1; i < a.size(); i++) g = std::max(g, a[i] - a[i - 1]); return deg(g);
}

}  // namespace

FitPts regionPoints(const Mesh& m, const Topo& t, const std::vector<int>& tag, int id, bool erode, size_t maxN) {
  FitPts q;
  std::vector<int> faces;
  for (size_t i = 0; i < tag.size(); i++) if (tag[i] == id) faces.push_back((int)i);
  std::vector<uint8_t> ring(m.V.size(), 255);   // 0 = Rand, 1.. = Abstand in Ringen, 255 = nicht beteiligt
  std::vector<int> vs; 
  for (int f : faces) for (int k = 0; k < 3; k++) if (ring[m.F[f][k]] == 255) { ring[m.F[f][k]] = 9; vs.push_back(m.F[f][k]); }
  for (int v : vs) for (int i = t.off[v]; i < t.off[v + 1]; i++) if (tag[t.vf[i]] != id) { ring[v] = 0; break; }
  int depth = erode ? 3 : 0;
  for (int d = 1; d <= depth; d++) for (int v : vs) if (ring[v] == 9)
    for (int i = t.off[v]; i < t.off[v + 1] && ring[v] == 9; i++) for (int k = 0; k < 3; k++) if (ring[m.F[t.vf[i]][k]] == d - 1) { ring[v] = (uint8_t)d; break; }
  int minRing = 0;
  if (erode) for (minRing = 3; minRing > 0; minRing--) {
    size_t c = 0; for (int v : vs) c += ring[v] >= minRing;
    if (c >= 25 && c >= vs.size() / 4) break;
  }
  size_t c = 0; for (int v : vs) c += ring[v] >= minRing;
  size_t st = std::max<size_t>(1, c / std::max<size_t>(1, maxN)), i = 0;
  for (int v : vs) if (ring[v] >= minRing && (i++ % st) == 0) {
    Vec3d n = Vec3d::Zero(); double a = 0;
    for (int j = t.off[v]; j < t.off[v + 1]; j++) if (tag[t.vf[j]] == id) {
      const Vec3i& F = m.F[t.vf[j]]; Vec3d x = (m.V[F[1]] - m.V[F[0]]).cast<double>().cross((m.V[F[2]] - m.V[F[0]]).cast<double>()); n += x; a += x.norm(); }
    if (a <= 0) continue;
    q.x.push_back(m.V[v].cast<double>()); q.n.push_back(n.normalized()); q.w.push_back(a / 6);
  }
  return q;
}

static void featureFromSurf(const Surf& s, Feature& f) {
  f.p = s.p; f.axis = s.n; f.radius = s.r; f.concave = s.concave;
  switch (s.k) {
    case SK::Plane: f.type = Type::Plane; f.concave = false; f.radius = 0; break;
    case SK::Cyl: f.type = s.concave ? Type::Bore : Type::Shaft; break;
    case SK::Sphere: f.type = Type::Sphere; f.axis = Vec3d::UnitZ(); break;
    case SK::Cone: f.type = Type::Cone; f.angle = deg(s.al); break;
    default: break;
  }
}

/// Endgültige Klassifizierung: Zylinder tangential zu zwei Ebenen mit < 200° -> Rundung
static void classifyFillets(Part& part) {
  for (auto& f : part.features) {
    if ((f.type != Type::Bore && f.type != Type::Shaft) || f.coverage >= 200) continue;
    int a = -1, b = -1; double best = -1;
    for (size_t i = 0; i < f.neighbors.size(); i++) for (size_t j = i + 1; j < f.neighbors.size(); j++) {
      const Feature *p = part.find(f.neighbors[i]), *q = part.find(f.neighbors[j]);
      if (!p || !q || p->type != Type::Plane || q->type != Type::Plane) continue;
      double c = p->axis.dot(q->axis);
      if (c < -0.97 || c > 0.985) continue;            // parallele Wände -> Langlochende
      auto tang = [&](const Feature& pl) {
        double d = std::fabs((f.p + f.axis * (f.length * 0.5) - pl.p).dot(pl.axis));
        return std::fabs(pl.axis.dot(f.axis)) < 0.12 && std::fabs(d - f.radius) < std::max(4 * part.tolerance, 0.2 * f.radius);
      };
      if (!tang(*p) || !tang(*q)) continue;
      double sc = std::min(p->area, q->area);
      if (sc > best) { best = sc; a = p->id; b = q->id; }
    }
    if (a >= 0) { f.type = Type::Fillet; f.a = a; f.b = b; f.angle = f.coverage; f.through = false; }
  }
  // Rundungsradius unter der Tangentialbedingung bestimmen: Achse(r) liegt im Abstand r zu beiden Ebenen
  Mesh& m = part.mesh; Topo t = buildTopo(m);
  // Schmale Rundungen werden bei starkem Rauschen gelegentlich als schräger ebener Streifen erkannt: als Rundung gegenprüfen (echte Fasen bleiben Ebenen)
  std::map<int, Feature> asPlane;
  for (auto& f : part.features) if (isSurface(f) && f.type != Type::Fillet && f.neighbors.size() >= 2) {
    bool pln = f.type == Type::Plane; if (!pln && !((f.type == Type::Cone && f.coverage < 200) || (f.type == Type::Sphere && f.coverage < 20) || ((f.type == Type::Shaft || f.type == Type::Bore) && f.radius > 2 * std::sqrt(f.area)))) continue;
    Vec3d fn = f.axis, fp = f.p; if (!pln) { Vec3d s = Vec3d::Zero(), c = Vec3d::Zero(); double w = 0; for (size_t i = 0; i < m.F.size(); i++) if (m.tag[i] == f.id) { Vec3d p0 = m.V[m.F[i][0]].cast<double>(), p1 = m.V[m.F[i][1]].cast<double>(), p2 = m.V[m.F[i][2]].cast<double>(), x = (p1 - p0).cross(p2 - p0); s += x; w += x.norm(); c += x.norm() * (p0 + p1 + p2) / 3; } if (w <= 0) continue; fn = s.normalized(); fp = c / w; }
    const Feature *a = nullptr, *b = nullptr;
    for (int i : f.neighbors) for (int j : f.neighbors) if (i < j) { const Feature *p = part.find(i), *q = part.find(j); if (!p || !q || p->type != Type::Plane || q->type != Type::Plane) continue;
      double an = deg(std::acos(std::clamp(p->axis.dot(q->axis), -1.0, 1.0))), x = deg(std::acos(std::clamp(p->axis.dot(fn), -1.0, 1.0))), y = deg(std::acos(std::clamp(q->axis.dot(fn), -1.0, 1.0)));
      if (an < 25 || an > 150 || x < 8 || y < 8 || std::fabs(x + y - an) > 4 || std::min(p->area, q->area) < 1.5 * f.area) continue; a = p; b = q; }
    if (!a) continue;
    Vec3d d = a->axis.cross(b->axis).normalized(), n = (a->axis + b->axis).normalized(); double half = 0.5 * std::acos(std::clamp(a->axis.dot(b->axis), -1.0, 1.0)); Mat3d M; M.row(0) = a->axis.transpose(); M.row(1) = b->axis.transpose(); M.row(2) = d.transpose();
    Vec3d e = M.inverse() * Vec3d(a->axis.dot(a->p), b->axis.dot(b->p), d.dot(fp)); double h = (fp - e).dot(n), r = std::fabs(h) / (1 / std::cos(half) - 1); if (r < 0.3 || r > 60) continue;
    double lo = 1e300, hi = -1e300; for (size_t i = 0; i < m.F.size(); i++) if (m.tag[i] == f.id) for (int k = 0; k < 3; k++) { double z = (m.V[m.F[i][k]].cast<double>() - fp).dot(d); lo = std::min(lo, z); hi = std::max(hi, z); } if (hi - lo < 1.5) continue;
    asPlane[f.id] = f; f.type = Type::Fillet; f.a = a->id; f.b = b->id; f.concave = h > 0; f.radius = r; f.axis = d; f.length = hi - lo; f.p = fp + d * lo; f.confidence = std::max(f.confidence, 0.9f); f.coverage = f.angle = deg(2 * half); f.through = false;
  }
  std::set<int> fitted;
  for (auto& f : part.features) {
    if (f.type != Type::Fillet) continue;
    const Feature &A = *part.find(f.a), &B = *part.find(f.b);
    Vec3d d = A.axis.cross(B.axis); if (d.norm() < 0.1) continue; d.normalize();
    if (d.dot(f.axis) < 0) d = -d;
    double sg = f.concave ? 1 : -1, len = f.length; Vec3d mid = f.p + f.axis * (0.5 * len);
    Mat3d M; M.row(0) = A.axis.transpose(); M.row(1) = B.axis.transpose(); M.row(2) = d.transpose();
    Mat3d Mi = M.inverse();
    Vec3d c0 = Mi * Vec3d(A.axis.dot(A.p), B.axis.dot(B.p), d.dot(mid)), cm = Mi * Vec3d(sg, sg, 0);
    Vec3d na = -sg * A.axis, nb = -sg * B.axis; double half = 0.5 * std::acos(std::clamp(na.dot(nb), -1.0, 1.0)); Vec3d bis = (na + nb).normalized();
    double r = f.radius;
    // Dreiecke der Umgebung einsammeln (Rundung + angrenzende Streifen)
    std::vector<int> reg; std::vector<uint8_t> seen(m.F.size(), 0);
    for (size_t i = 0; i < m.F.size(); i++) if (m.tag[i] == f.id) { reg.push_back((int)i); seen[i] = 1; }
    auto cen = [&](int i) { return Vec3d((m.V[m.F[i][0]] + m.V[m.F[i][1]] + m.V[m.F[i][2]]).cast<double>() / 3); };
    double rmax = 2.2 * f.radius + 2;
    for (size_t j = 0; j < reg.size(); j++) for (int k = 0; k < 3; k++) { int g = t.ff[reg[j]][k]; if (g < 0 || seen[g] || (m.tag[g] != A.id && m.tag[g] != B.id && m.tag[g] != -1)) continue;
      Vec3d q = cen(g) - mid; double s = q.dot(d); if (std::fabs(s) > 0.5 * len || (q - d * s).norm() > rmax) continue; seen[g] = 1; reg.push_back(g); }
    double best = r, be = 1e300;
    for (int it = 0; it < 30; it++) {
      double gsum = 0, hsum = 0, e = 0; int n = 0; Vec3d c = c0 + cm * r;
      for (int i : reg) { Vec3d x = cen(i); x -= d * d.dot(x - c); Vec3d q = x - c; double l = q.norm(); if (l < 1e-9) continue; q /= l;
        if (std::fabs(d.dot(cen(i) - mid)) > 0.5 * len - 0.8) continue;
        if (std::acos(std::clamp(q.dot(bis), -1.0, 1.0)) > half * 0.92) continue;
        double res = l - r; if (std::fabs(res) > 0.5 * r + 3 * part.tolerance) continue; double J = -q.dot(cm) - 1; gsum += J * res; hsum += J * J; e += res * res; n++; }
      if (n < 8 || hsum <= 0) break;
      e /= n; if (e < be) { be = e; best = r; }
      double st = -gsum / hsum; r = std::clamp(r + std::clamp(st, -0.3 * r, 0.3 * r), 0.2 * f.radius, 3 * f.radius);
      if (std::fabs(st) < 1e-7) break;
    }
    if (be > 1e200 || std::sqrt(be) > 1.2 * part.tolerance) continue;
    r = best; Vec3d c = c0 + cm * r;
    if (auto it = asPlane.find(f.id); it != asPlane.end()) {      // Bogen muss deutlich besser passen als die Ebene
      double ec = 0, ep = 0; int n = 0; Surf pl = surfOf(it->second); for (int i : reg) { Vec3d x = cen(i), q = x - c; q -= d * d.dot(q); double l = q.norm(); if (l < 1e-9 || std::acos(std::clamp(q.dot(bis) / l, -1.0, 1.0)) > half * 0.92 || std::fabs(l - r) > 0.5 * r + 3 * part.tolerance) continue; ec += (l - r) * (l - r); ep += pl.dist(x) * pl.dist(x); n++; }
      if (n < 20 || ep < (it->second.type == Type::Plane ? 2.0 : 0.9) * ec) continue; }
    fitted.insert(f.id); f.confidence = std::max(f.confidence, 0.9f);      // Tangentialbedingung an beide Nachbarn erfüllt
    f.radius = r; f.axis = d; f.p = c + d * d.dot(f.p - c);
    for (int i : reg) {
      Vec3d x = cen(i), q = x - c; q -= d * d.dot(q); double l = q.norm(); q /= std::max(l, 1e-9);
      double an = std::acos(std::clamp(q.dot(bis), -1.0, 1.0));
      if (an < half) { if (std::fabs(l - r) < 1.5 * part.tolerance) m.tag[i] = f.id; }
      else if (m.tag[i] == f.id) m.tag[i] = q.dot(na) > q.dot(nb) ? A.id : B.id;
    }
  }
  for (auto& [id, old] : asPlane) if (!fitted.count(id)) if (Feature* f = part.find(id)) *f = old;
}

Part analyze(const Mesh& in, const AnalyzeOptions& o, const Progress& prog) {
  Part part;
  part.mesh = in;
  part.mesh.tag.clear();
  cleanMesh(part.mesh);
  if (part.mesh.empty()) throw Error("Das Modell enthält keine Flächen – bitte zuerst scannen oder ein Netz laden.");
  report(prog, 0.02f, "Netz vorbereiten");
  Seg S(part.mesh);
  S.sigma = S.estimateNoise();
  report(prog, 0.08f, "Normalen filtern");
  S.filterNormals();
  double sens = std::clamp(o.sensitivity, 0.0, 1.0);
  S.tol = o.tolerance > 0 ? o.tolerance : std::clamp(3.5 * S.sigma, std::max(0.03, 2e-4 * S.diag), std::max(0.5, 0.01 * S.diag));
  const double h = S.h, tol = S.tol;
  double minArea = o.minArea > 0 ? o.minArea : std::max(1.5, 40 * h * h) * std::pow(2.0, 1 - 2 * sens);
  double leak = 1.35 + 0.35 * sens;
  report(prog, 0.15f, "Flächen erkennen");

  // Keimreihenfolge: Abstand (in Ringen) zu scharfen Stellen, größte zuerst
  size_t nf = S.nf;
  std::vector<int> ring(nf, 1 << 20), queue; queue.reserve(nf);
  double sharp = std::max(rad(9), 2.5 * S.adjAngle());
  { float ca = (float)std::cos(sharp);
    for (size_t i = 0; i < nf; i++) for (int k = 0; k < 3; k++) { int g = S.t.ff[i][k]; if (g < 0 || S.fn[i].dot(S.fn[g]) < ca) { ring[i] = 0; queue.push_back((int)i); break; } }
    for (size_t i = 0; i < queue.size(); i++) for (int k = 0; k < 3; k++) { int g = S.t.ff[queue[i]][k]; if (g >= 0 && ring[g] > ring[queue[i]] + 1) { ring[g] = ring[queue[i]] + 1; queue.push_back(g); } } }
  std::vector<int> order(nf);
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return ring[a] > ring[b]; });
  std::vector<uint8_t> done(nf, 0);
  std::vector<Surf> regs;
  std::vector<double> contrast;
  std::vector<int> pat, tmp; FitPts q;
  double hp = std::max(h, 4 * S.sigma);
  size_t processed = 0;
  for (size_t oi = 0; oi < nf; oi++) {
    int seed = order[oi];
    if ((oi & 8191) == 0) report(prog, 0.15f + 0.6f * std::max((float)oi / nf, (float)processed / nf), "Flächen erkennen");
    if (done[seed] || S.lab[seed] != -1) continue;
    Cand best; bool have = false;
    S.patch(seed, 2.5 * hp, pat);
    std::vector<int> small = pat;
    { Surf s; S.points(pat, q, 400);
      Cand c;
      if (pat.size() >= 6 && fitPlane(q, s, nullptr) && S.growRefine(pat, s, c)) { best = std::move(c); have = true; } }
    auto consider = [&](Cand& c) {
      if (c.s.k == SK::Cyl || c.s.k == SK::Cone) { if (coverageOf(c.s, S.fc, S.fa, c.faces) < 25) return; }
      bool take = !have || c.area > 1.2 * best.area;
      if (have && !take && c.s.k == SK::Cone && best.s.k == SK::Cyl && c.area > 0.95 * best.area && c.rms * c.rms < 0.75 * best.rms * best.rms && c.s.al > rad(2)) take = true;
      if (have && !take && best.s.k != SK::Plane && c.area > 0.97 * best.area && c.rms < 0.7 * best.rms) take = true;
      if (take) { best = std::move(c); have = true; }
    };
    auto tryKind = [&](SK k, const std::vector<int>& pt, double planeRms) {
      Surf s; bool ok = k == SK::Cyl ? initCyl(q, s) : k == SK::Sphere ? initSphere(q, s) : initCone(q, s);
      double r = 0;
      if (!ok || !refine(q, s, &r) || s.r > 3 * S.diag) return 0.0;
      if (r > 0.93 * planeRms || r > tol) return 0.0;
      Cand c;
      if (!S.growRefine(pt, s, c)) return 0.0;
      double a = c.area; consider(c); return a;
    };
    // große Ebene: nur prüfen, ob die Reststreuung systematisch gekrümmt ist
    bool planeBig = have && best.area > 60 * hp * hp * 3;
    if (planeBig) {
      S.points(best.faces, q, 1500); double pr = 0; Surf sp = best.s; fitPlane(q, sp, &pr);
      std::vector<int> pf = best.faces;
      tryKind(SK::Cyl, pf, 0.95 * pr); 
      if (best.s.k == SK::Plane) { S.points(pf, q, 1500); tryKind(SK::Sphere, pf, 0.95 * pr); }
      if (best.s.k == SK::Cyl) { S.points(pf, q, 1500); tryKind(SK::Cone, pf, 0.95 * pr); }
    } else {
      double done3[3] = {0, 0, 0};
      for (double R : {3.0, 6.0, 12.0}) {
        S.patch(seed, R * hp, pat);
        if (pat.size() < 14) continue;
        double pa = S.areaOf(pat);
        S.points(pat, q, 600);
        double pr = 0; Surf sp; if (!fitPlane(q, sp, &pr)) continue;
        int i = 0;
        for (SK k : {SK::Cyl, SK::Sphere, SK::Cone}) { if (done3[i] < 3 * pa) done3[i] = std::max(done3[i], tryKind(k, pat, pr)); i++; }
      }
    }
    // Zylinder, der beim Lockern der Toleranz stark weiterwächst: Kegel mit mehreren Startwinkeln versuchen
    if (have && best.s.k != SK::Plane && best.s.k != SK::Cone && best.area > 0.3 * minArea) {
      double a1, a2; S.grow(best.faces, best.s, tol, S.angTol, 1e300, true, tmp, a1); S.grow(best.faces, best.s, 2 * tol, 1.5 * S.angTol, 1e300, true, tmp, a2);
      if (a2 > 1.22 * a1 || best.rms > 0.4 * tol) {
        S.points(best.faces, q, 1500);
        Surf cy = best.s; double r0 = 0;
        if (cy.k == SK::Cyl || (initCyl(q, cy) && refine(q, cy, &r0))) {
          Vec3d c = Vec3d::Zero(); for (auto& x : q.x) c += x; c /= (double)q.x.size();
          Vec3d N = cy.grad(c), x0 = cy.project(c); Surf bs; double br = 1e300;
          for (double al : {20.0, 45.0, 68.0}) for (double sg : {-1.0, 1.0}) {
            Vec3d g = sg * cy.n; double a = rad(al); Surf k; k.k = SK::Cone; k.concave = cy.concave; k.al = a;
            k.n = (std::cos(a) * g - std::sin(a) * N).normalized(); k.r = cy.r * std::cos(a); k.p = x0 - k.r * (std::sin(a) * g + std::cos(a) * N);
            double r = 0; if (refine(q, k, &r) && r < br) { br = r; bs = k; }
          }
          Cand c2; if (br < tol && bs.al > rad(2) && bs.al < rad(80) && S.growRefine(best.faces, bs, c2)) consider(c2);
        }
      }
    }
    bool ok = have && best.area >= minArea && S.coreCount(best.faces) >= 6;
    double ratio = 1;
    if (ok) {
      double a1, a2; S.grow(best.faces, best.s, tol, S.angTol, 1e300, true, tmp, a1); S.grow(best.faces, best.s, 2 * tol, 1.5 * S.angTol, 1e300, true, tmp, a2);
      ratio = a2 / std::max(a1, best.area);
      // sehr kleine Flächen: Übergangszone am Rand abziehen
      double per = 3.5 * std::sqrt(best.area) * 1.5 * h;
      if ((a2 - per) / std::max(a1, best.area) > leak) ok = false;
    }
    if (!ok) { for (int f : small) if (S.lab[f] == -1) done[f] = 1; processed += small.size(); continue; }
    int id = (int)regs.size();
    for (int f : best.faces) S.lab[f] = id;
    processed += best.faces.size();
    regs.push_back(best.s); contrast.push_back(ratio);
  }
  report(prog, 0.78f, "Flächen zuordnen");

  // Randzuordnung im Wettbewerb, danach Neuausgleich (Kernbereich ohne Kantenverrundung)
  std::vector<double> rt(regs.size(), tol); std::vector<uint8_t> closedCyl(regs.size(), 0);      // eigene Toleranz (unrunde Bohrungen), sicherer Umlauf
  auto relabel = [&](int sweeps) {
    const double ca0 = std::cos(S.angTol * 1.15), ca1 = std::cos(rad(50));
    for (int sw = 0; sw < sweeps; sw++) {
      std::atomic<size_t> ch{0};
      std::vector<int> nl = S.lab;
      parallelFor(nf, 4096, [&](size_t i) {
        int c[4], n = 0; c[n++] = S.lab[i]; bool diff = false;
        for (int k = 0; k < 3; k++) { int g = S.t.ff[i][k]; if (g < 0) continue; int l = S.lab[g]; if (l != S.lab[i]) { diff = true; if (l >= 0) c[n++] = l; } }
        if (!diff) return;
        double bc = 1e9; int bl = -1; Vec3d x = S.fc[i].cast<double>(), nn = S.fn[i].cast<double>();
        for (int k = 0; k < n; k++) { if (c[k] < 0) continue; const Surf& s = regs[c[k]];
          double d = std::fabs(s.dist(x)), cs = s.normal(x).dot(nn); if (d > rt[c[k]] || cs < (closedCyl[c[k]] ? ca1 : ca0)) continue;
          double an = std::acos(std::clamp(cs, -1.0, 1.0)); double cost = d * d / (rt[c[k]] * rt[c[k]]) + an * an / (S.angTol * S.angTol);
          if (cost < bc) { bc = cost; bl = c[k]; } }
        if (bl != S.lab[i]) { nl[i] = bl; ch++; }
      });
      S.lab.swap(nl);
      if (!ch.load()) break;
    }
  };
  std::vector<double> rmsv(regs.size(), 0);
  auto refitAll = [&] {
    parallelFor(regs.size(), 1, [&](size_t r) {      // je Fläche unabhängig
      FitPts p = regionPoints(part.mesh, S.t, S.lab, (int)r, true, 6000);
      if (p.x.size() < 10) return;
      Surf s = regs[r];
      if (refine(p, s, &rmsv[r]) && (s.k == SK::Plane || s.r < 3 * S.diag)) regs[r] = s;
    });
  };
  refitAll();
  // Kleine ebene Flächen mit verrundetem Rand (z. B. Bohrungsgrund) sehen wie flache Kugeln aus: Inneres ohne Randzone prüfen
  {
    std::vector<std::vector<int>> rf(regs.size()); for (size_t i = 0; i < nf; i++) if (S.lab[i] >= 0) rf[S.lab[i]].push_back((int)i);
    // Teilkegel, die ein Zylinder praktisch ebenso gut beschreibt
    for (size_t r = 0; r < regs.size(); r++) if (regs[r].k == SK::Cone && std::fabs(regs[r].al) < rad(25) && rf[r].size() >= 20) {
      FitPts q = regionPoints(part.mesh, S.t, S.lab, (int)r, true, 6000); Surf c = regs[r]; double e = 0, ec = 0; Vec3d m = Vec3d::Zero(); for (auto& x : q.x) { double d = c.dist(x); e += d * d; m += x; } e = std::sqrt(e / std::max<size_t>(1, q.x.size())); m /= std::max<size_t>(1, q.x.size());
      double z = (m - c.p).dot(c.n); c.k = SK::Cyl; c.r += z * std::tan(c.al); c.al = 0; if (!(c.r > 0) || !refine(q, c, &ec) || ec > 1.12 * e + 0.02 * tol) continue; c.concave = regs[r].concave; regs[r] = c; rmsv[r] = ec; }
    std::vector<int> ring(nf, 0); int R = std::clamp((int)std::ceil(std::max(0.8, 2.5 * h) / (0.6 * h)), 3, 12);
    for (size_t r = 0; r < regs.size(); r++) if (regs[r].k != SK::Plane && rf[r].size() >= 40) {
      if (regs[r].k == SK::Cone ? std::fabs(regs[r].al) < rad(70) : regs[r].r < 1.5 * std::sqrt(S.areaOf(rf[r]))) continue;      // deutlich gekrümmt
      std::vector<int> cur, nx; for (int f : rf[r]) for (int k = 0; k < 3; k++) { int g = S.t.ff[f][k]; if (g < 0 || S.lab[g] != (int)r) { ring[f] = 1; cur.push_back(f); break; } }
      for (int d = 2; d <= R; d++) { nx.clear(); for (int f : cur) for (int k = 0; k < 3; k++) { int g = S.t.ff[f][k]; if (g >= 0 && S.lab[g] == (int)r && !ring[g]) { ring[g] = d; nx.push_back(g); } } cur.swap(nx); }
      FitPts q; for (int f : rf[r]) if (!ring[f]) { q.x.push_back(S.fc[f].cast<double>()); q.n.push_back(S.fn[f].cast<double>()); q.w.push_back(S.fa[f]); }
      if (q.x.size() < 20) continue;
      Surf s; double e = 0, ep = 0; if (!fitPlane(q, s, &ep)) continue; for (auto& x : q.x) { double d = regs[r].dist(x); e += d * d; } e = std::sqrt(e / q.x.size());
      if (ep <= 1.25 * e + 0.04 * tol) { Vec3d mn = Vec3d::Zero(); for (auto& n : q.n) mn += n; if (s.n.dot(mn) < 0) s.n = -s.n; regs[r] = s; rmsv[r] = ep; }
    }
  }
  relabel(6); refitAll(); relabel(4);
  // Zweiter Weg für Bohrungen/Zapfen: kreisförmige Ränder ebener Flächen sind sichere Keime
  {
    std::vector<int> pl; for (size_t r = 0; r < regs.size(); r++) if (regs[r].k == SK::Plane) pl.push_back((int)r);
    std::vector<std::vector<std::pair<int, int>>> be(regs.size());
    for (size_t i = 0; i < nf; i++) if (S.lab[i] >= 0 && regs[S.lab[i]].k == SK::Plane) for (int k = 0; k < 3; k++) { int g = S.t.ff[i][k]; if (g >= 0 && S.lab[g] != S.lab[i]) be[S.lab[i]].push_back({(int)i, k}); }
    std::vector<double> regArea(regs.size(), 0); for (size_t i = 0; i < nf; i++) if (S.lab[i] >= 0) regArea[S.lab[i]] += S.fa[i];
    int before = (int)regs.size();
    for (int r : pl) {
      std::unordered_multimap<int, int> nx; std::vector<uint8_t> us(be[r].size(), 0); auto from = [&](int e) { return part.mesh.F[be[r][e].first][be[r][e].second]; }; auto to = [&](int e) { return part.mesh.F[be[r][e].first][(be[r][e].second + 1) % 3]; };
      for (int e = 0; e < (int)be[r].size(); e++) nx.emplace(from(e), e);
      const Surf P = regs[r]; Vec3d e1, e2; frameOf(P.n, e1, e2);
      for (int e0 = 0; e0 < (int)be[r].size(); e0++) if (!us[e0]) {
        std::vector<int> lp; int e = e0; while (e >= 0) { us[e] = 1; lp.push_back(e); int n = -1; auto R = nx.equal_range(to(e)); for (auto it = R.first; it != R.second; ++it) if (!us[it->second]) { n = it->second; break; } e = n; }
        if (lp.size() < 10 || to(lp.back()) != from(lp[0])) continue;
        // Kreis durch die Schleife
        Eigen::Matrix3d M = Eigen::Matrix3d::Zero(); Vec3d B = Vec3d::Zero(); auto uv = [&](int v) { Vec3d d = part.mesh.V[v].cast<double>() - P.p; return Vec3d(d.dot(e1), d.dot(e2), 1); };
        for (int q0 : lp) { Vec3d J = uv(from(q0)); double z = J[0] * J[0] + J[1] * J[1]; M += J * J.transpose(); B += z * J; }
        Vec3d sol = M.ldlt().solve(B); double cx = sol[0] / 2, cy = sol[1] / 2, rr = std::sqrt(std::max(0.0, sol[2] + cx * cx + cy * cy)), er = 0, turn = 0, last = 0;
        for (size_t i = 0; i <= lp.size(); i++) { Vec3d J = uv(from(lp[i % lp.size()])); double l = std::hypot(J[0] - cx, J[1] - cy), a = std::atan2(J[1] - cy, J[0] - cx); if (i < lp.size()) er += (l - rr) * (l - rr); if (i) turn += std::remainder(a - last, 2 * kPi); last = a; }
        er = std::sqrt(er / lp.size()); if (!(rr > 0.4) || rr > 0.5 * S.diag || er > std::max(tol, 0.1 * rr) || std::fabs(std::fabs(turn) - 2 * kPi) > 0.2) continue;
        // angrenzende Wand einsammeln (jede Zuordnung außer der Ebene selbst)
        Surf c; c.k = SK::Cyl; c.p = P.p + e1 * cx + e2 * cy; c.n = P.n; c.r = rr; double sgn = 0; std::vector<int> wall; int id = ++S.cur;
        auto radial = [&](int f) { Vec3d d = S.fc[f].cast<double>() - c.p; return Vec3d(d - c.n * d.dot(c.n)); };
        auto take = [&](int g) { if (g < 0 || S.stamp[g] == id || S.lab[g] == r) return; S.stamp[g] = id; Vec3d q0 = radial(g); double l = q0.norm(), an = S.fn[g].cast<double>().dot(c.n); if (l < 0.7 * rr || l > 1.15 * rr + 0.3 || std::fabs(an) > 0.64 || std::fabs(S.fn[g].cast<double>().dot(q0)) < 0.45 * l) return; wall.push_back(g); };
        for (int q0 : lp) { int f = be[r][q0].first, g = S.t.ff[f][be[r][q0].second]; take(g); if (g >= 0) for (int k = 0; k < 3; k++) for (int j = S.t.off[part.mesh.F[g][k]]; j < S.t.off[part.mesh.F[g][k] + 1]; j++) take(S.t.vf[j]); }
        // Verrundung überbrücken: von der Schleife aus wenige Ringe über noch schräge Dreiecke gehen
        if (wall.size() < 8) { std::vector<int> cur1, seen; int br = ++S.cur; for (int q0 : lp) { int g = S.t.ff[be[r][q0].first][be[r][q0].second]; if (S.stamp[g] != br) { S.stamp[g] = br; cur1.push_back(g); } } seen = cur1;
          for (size_t i = 0; i < seen.size(); i++) for (int k = 0; k < 3; k++) { int g = S.t.ff[seen[i]][k]; if (g < 0 || S.stamp[g] == br || S.lab[g] == r) continue; double l = radial(g).norm(); if (std::fabs(l - rr) > 0.35 * rr || std::fabs(P.dist(S.fc[g].cast<double>())) > 1.7) continue; S.stamp[g] = br; seen.push_back(g); }
          id = ++S.cur; wall.clear(); for (int f : seen) take(f); }
        for (size_t i = 0; i < wall.size(); i++) for (int k = 0; k < 3; k++) take(S.t.ff[wall[i]][k]);
        if (wall.size() < 24) continue;
        std::vector<double> rs; for (int f : wall) { Vec3d q0 = radial(f); rs.push_back(q0.norm()); sgn += S.fa[f] * S.fn[f].cast<double>().dot(q0) / rs.back(); } std::nth_element(rs.begin(), rs.begin() + rs.size() / 2, rs.end()); c.r = rs[rs.size() / 2]; c.concave = sgn < 0;
        double T = tol, rms = 0; std::vector<int> in; bool good = true;
        for (int it = 0; it < 6 && good; it++) {
          T = std::clamp(0.012 * c.r + 2.5 * S.sigma, tol, std::max(tol, 0.25)); double lim = it == 0 ? std::max(2.5 * T, 0.08 * c.r) : it == 1 ? 1.6 * T : T; in.clear();
          for (int f : wall) if (std::fabs(c.dist(S.fc[f].cast<double>())) < lim && c.normal(S.fc[f].cast<double>()).dot(S.fn[f].cast<double>()) > 0.6) in.push_back(f);
          if (in.size() < 24) { good = false; break; } S.points(in, q, 4000); Surf n = c; if (!refine(q, n, &rms) || std::fabs(n.n.dot(P.n)) < std::cos(rad(8)) || n.r > 1.3 * rr || n.r < 0.6 * rr) { good = false; break; } n.concave = c.concave; c = n; }
        if (!good || rms > 0.6 * T || maxGap(c, S.fc, in) > 40) continue;
        double lo = 1e300, hi = -1e300, A = 0; std::map<int, double> got; for (int f : in) { double z = (S.fc[f].cast<double>() - c.p).dot(c.n); lo = std::min(lo, z); hi = std::max(hi, z); A += S.fa[f]; got[S.lab[f]] += S.fa[f]; }
        if (hi - lo < 0.2 * c.r && hi - lo < 1.2 * h) { if (hi - lo < 0.1 * c.r) continue; } if (A < 0.55 * 2 * kPi * c.r * (hi - lo)) continue;
        // schon einwandfrei als ein Zylinder erkannt?
        bool have1 = false; std::set<int> steal; for (auto& [l, a] : got) if (l >= 0) { const Surf& o = regs[l]; if (a > 0.9 * A && regArea[l] < 1.35 * A && (o.k == SK::Cyl || o.k == SK::Cone) && !closedCyl[l]) { have1 = o.k == SK::Cone || rmsv[l] < 0.6 * tol; } if (closedCyl[l] && a > 0.5 * A) have1 = true; if (a > 0.75 * regArea[l]) steal.insert(l); }
        if (have1) { for (auto& [l, a] : got) if (l >= 0 && a > 0.9 * A && regs[l].k == SK::Cyl) closedCyl[l] = 1, rt[l] = std::max(rt[l], T); continue; }
        int nid = (int)regs.size(); double na = 0; for (int f : in) if (S.lab[f] < 0 || steal.count(S.lab[f])) { if (S.lab[f] >= 0) regArea[S.lab[f]] -= S.fa[f]; S.lab[f] = nid; na += S.fa[f]; }
        regs.push_back(c); contrast.push_back(1.0); rmsv.push_back(rms); rt.push_back(T); closedCyl.push_back(1); regArea.push_back(na); be.emplace_back();
      } }
    if ((int)regs.size() > before) { for (size_t i = 0; i < nf; i++) if (S.lab[i] >= 0 && S.lab[i] < before && regArea[S.lab[i]] < 0.25 * minArea) S.lab[i] = -1; }
    relabel(6);
  }
  // benachbarte gleiche Flächen zusammenfassen
  {
    double W = std::max(2.5, 8 * h);
    std::map<int, Surf> sm; for (size_t i = 0; i < regs.size(); i++) sm[(int)i] = regs[i];
    std::vector<int> ab = absorbTransitions(part.mesh, S.t, S.lab, W, h, sm, tol);
    std::set<std::pair<int, int>> adj;
    for (size_t i = 0; i < nf; i++) for (int k = 0; k < 3; k++) { int g = S.t.ff[i][k]; if (g >= 0 && ab[i] >= 0 && ab[g] > ab[i]) adj.insert({ab[i], ab[g]}); }
    std::vector<int> root(regs.size()); std::iota(root.begin(), root.end(), 0);
    std::function<int(int)> fd = [&](int x) { while (root[x] != x) x = root[x] = root[root[x]]; return x; };
    bool again = true; for (int pass = 0; pass < 3 && again; pass++) { again = false;      // nach einer Verschmelzung können weitere Paare passen
    for (auto [a, b] : adj) {
      int ra = fd(a), rb = fd(b);
      if (ra == rb || (regs[ra].k != SK::Plane && regs[ra].concave != regs[rb].concave)) continue;
      const Surf &sa = regs[ra], &sb = regs[rb];
      auto rmsOf = [](const FitPts& p, const Surf& s) { double e = 0; for (auto& x : p.x) { double d = s.dist(x); e += d * d; } return std::sqrt(e / std::max<size_t>(1, p.x.size())); };
      if (sa.k != sb.k) {     // Teilstück, das nur zufällig als andere Form angenähert wurde (z. B. Kegel auf einer Kugelkappe)
        if (sa.k == SK::Plane || sb.k == SK::Plane) continue;
        FitPts pa = regionPoints(part.mesh, S.t, S.lab, ra, true, 2000), pb = regionPoints(part.mesh, S.t, S.lab, rb, true, 2000); double ea = rmsOf(pa, sa), eb = rmsOf(pb, sb);
        bool af = (int)sa.k < (int)sb.k; Surf s = af ? sa : sb; double r = 0; const FitPts& own = af ? pa : pb; if (own.x.size() < 20) continue;
        FitPts pj = pa; pj.x.insert(pj.x.end(), pb.x.begin(), pb.x.end()); pj.n.insert(pj.n.end(), pb.n.begin(), pb.n.end()); pj.w.insert(pj.w.end(), pb.w.begin(), pb.w.end());
        if (!refine(pj, s, &r) || rmsOf(pa, s) > 1.1 * ea + 0.04 * tol || rmsOf(pb, s) > 1.1 * eb + 0.04 * tol) continue;
        root[rb] = ra; regs[ra] = s; rt[ra] = std::max(rt[ra], rt[rb]); closedCyl[ra] |= closedCyl[rb]; for (auto& l : S.lab) if (l == rb) l = ra;
        again = true; continue; }
      if (sa.k != SK::Sphere && std::fabs(sa.n.dot(sb.n)) < std::cos(rad(8))) continue;
      if (sa.k == SK::Plane && sa.n.dot(sb.n) < 0) continue;
      if (sa.k != SK::Plane && std::fabs(sa.r - sb.r) > std::max(3 * tol, 0.15 * sa.r) && sa.k != SK::Cone) continue;
      FitPts pa = regionPoints(part.mesh, S.t, S.lab, ra, true, 2000), pb = regionPoints(part.mesh, S.t, S.lab, rb, true, 2000);
      double ea = rmsOf(pa, sa), eb = rmsOf(pb, sb);
      FitPts pj = pa; pj.x.insert(pj.x.end(), pb.x.begin(), pb.x.end()); pj.n.insert(pj.n.end(), pb.n.begin(), pb.n.end()); pj.w.insert(pj.w.end(), pb.w.begin(), pb.w.end());
      Surf s = pa.x.size() > pb.x.size() ? sa : sb; double r = 0;
      if (!refine(pj, s, &r)) continue;
      double ja = rmsOf(pa, s), jb = rmsOf(pb, s), lim = std::max(1.25, 1.0) , base = 0.12 * tol;
      if (ja > lim * ea + base || jb > lim * eb + base) continue;
      root[rb] = ra; regs[ra] = s; rt[ra] = std::max(rt[ra], rt[rb]); closedCyl[ra] |= closedCyl[rb]; again = true;
      for (auto& l : S.lab) if (l == rb) l = ra;
    } }
  }
  relabel(4); refitAll(); relabel(4); refitAll();
  report(prog, 0.88f, "Merkmale ableiten");

  // Inseln/zu kleine Flächen verwerfen, winzige Löcher schließen
  {
    std::vector<int> comp(nf, -1), st; 
    for (size_t i = 0; i < nf; i++) if (comp[i] < 0) {
      st.assign(1, (int)i); comp[i] = (int)i; double a = 0; std::set<int> nb; int l = S.lab[i];
      for (size_t j = 0; j < st.size(); j++) { a += S.fa[st[j]]; for (int k = 0; k < 3; k++) { int g = S.t.ff[st[j]][k]; if (g < 0) { nb.insert(-9); continue; } if (S.lab[g] != l) { nb.insert(S.lab[g]); continue; } if (comp[g] < 0) { comp[g] = (int)i; st.push_back(g); } } }
      if (l >= 0 && a < (closedCyl[l] ? 0.05 : 0.4) * minArea) { int to = nb.size() == 1 && *nb.begin() >= 0 ? *nb.begin() : -1; for (int f : st) S.lab[f] = to; }
      if (l < 0 && nb.size() == 1 && *nb.begin() >= 0 && a < 40 * h * h) {
        const Surf& s = regs[*nb.begin()]; double mx = 0; for (int f : st) mx = std::max(mx, std::fabs(s.dist(S.fc[f].cast<double>())));
        if (mx < 1.6 * rt[*nb.begin()]) for (int f : st) S.lab[f] = *nb.begin();
      }
    }
  }
  // Merkmale aufbauen: nach Fläche sortierte, stabile ids
  std::vector<std::vector<int>> rf(regs.size());
  for (size_t i = 0; i < nf; i++) if (S.lab[i] >= 0) rf[S.lab[i]].push_back((int)i);
  std::vector<int> idx;
  for (size_t r = 0; r < regs.size(); r++) if (!rf[r].empty() && S.areaOf(rf[r]) >= (closedCyl[r] ? 0.1 : 0.8) * minArea) idx.push_back((int)r);
  std::vector<double> ar(regs.size(), 0); for (int r : idx) ar[r] = S.areaOf(rf[r]);
  std::sort(idx.begin(), idx.end(), [&](int a, int b) { return ar[a] > ar[b]; });
  std::vector<int> newId(regs.size(), -1);
  // Abgrenzung der Ebenen mit den endgültigen Parametern neu bewerten (die erste Schätzung kann noch gekrümmt gewesen sein)
  for (int r : idx) if (regs[r].k == SK::Plane && ar[r] > 150) { double a1, a2; S.grow(rf[r], regs[r], tol, S.angTol, 1e300, true, tmp, a1); S.grow(rf[r], regs[r], 2 * tol, 1.5 * S.angTol, 1e300, true, tmp, a2); contrast[r] = std::min(contrast[r], a2 / std::max(a1, ar[r])); }
  // Rauschen aus den Ebenen verfeinern
  double sw = 0, ss = 0;
  for (int r : idx) if (regs[r].k == SK::Plane) { sw += ar[r]; ss += ar[r] * rmsv[r]; }
  part.noise = sw > 0 ? std::max(S.sigma, ss / sw) : S.sigma;
  part.tolerance = tol;
  for (size_t i = 0; i < idx.size(); i++) {
    Feature f; f.id = (int)i; newId[idx[i]] = (int)i;
    featureFromSurf(regs[idx[i]], f);
    f.confidence = (float)std::clamp((leak + 0.3 - contrast[idx[i]]) / 0.5, 0.05, 1.0);
    part.features.push_back(f);
  }
  part.mesh.tag.resize(nf);
  for (size_t i = 0; i < nf; i++) part.mesh.tag[i] = S.lab[i] >= 0 ? newId[S.lab[i]] : -1;
  updateFeatures(part, true);
  classifyFillets(part);
  updateFeatures(part, true);
  for (auto& f : part.features) if (isSurface(f)) {
    bool round = (f.type == Type::Bore || f.type == Type::Shaft) && f.coverage >= 330;      // geschlossen umlaufend: leichte Unrundheit (~1 % vom Radius) mindert die Sicherheit kaum
    double qr = std::clamp(1.6 - 0.6 * f.rms / std::max({part.noise, 0.25 * tol, 0.01, round ? 0.01 * f.radius : 0.0}), 0.1, 1.0);
    double qs = std::clamp(f.area / (4 * minArea), round ? 0.6 : 0.3, 1.0);
    double qc = f.type == Type::Bore || f.type == Type::Shaft || f.type == Type::Cone ? std::clamp(0.4 + f.coverage / 300, 0.4, 1.0) : 1.0;
    f.confidence = (float)std::clamp(f.confidence * qr * std::sqrt(qs) * qc, 0.02, 1.0);
  }
  // Unsichere Teilflächen (meist Freiform, stückweise angenähert) wieder als Freiform führen
  std::set<int> drop; for (auto& f : part.features) if (isSurface(f)) { double lim = 0.5; bool cyl = f.type == Type::Bore || f.type == Type::Shaft;
    if (f.type == Type::Sphere && f.coverage < 20) lim = 0.75; else if (f.type == Type::Cone && f.coverage < 200) lim = 0.65;
    else if ((cyl || (f.type == Type::Cone && f.angle < 72)) && f.coverage >= 300) lim = 0.3; else if (cyl && f.coverage >= 170) lim = 0.42;      // geschlossener Umlauf ist selbst ein starkes Indiz
    else if (f.type == Type::Plane) { lim = 0.4; if (f.neighbors.size() == 1) if (const Feature* g = part.find(f.neighbors[0])) if ((g->type == Type::Bore || g->type == Type::Shaft) && g->coverage > 300) lim = 0.2; }      // Bohrungsgrund/Stirnfläche
    if (f.confidence < lim) drop.insert(f.id);
    // schmale Verrundungsstreifen (Scan-Kanten) sind Übergang, keine eigene Fläche
    if ((f.type == Type::Fillet || f.type == Type::Bore || f.type == Type::Shaft) && f.coverage < 200 && f.radius * rad(f.coverage) < 1.2) drop.insert(f.id); }
  for (int i : drop) { const Feature* f = part.find(i); LOGI("cad", "Unsichere Fläche verworfen: Typ %d, Konf. %.2f, %.1f mm², rms %.3f, Abdeckung %.0f, r %.2f", (int)f->type, f->confidence, f->area, f->rms, f->coverage, f->radius); }
  if (!drop.empty()) {
    for (auto& f : part.features) if (f.type == Type::Fillet && (drop.count(f.a) || drop.count(f.b))) drop.insert(f.id);
    for (int& l : part.mesh.tag) if (l >= 0 && drop.count(l)) l = -1;
    part.features.erase(std::remove_if(part.features.begin(), part.features.end(), [&](const Feature& f) { return !isSurface(f) || drop.count(f.id); }), part.features.end());
    updateFeatures(part, true);
  }
  for (auto& f : part.features) if (!isSurface(f)) {
    float c = 1; for (int i : {f.a, f.b}) if (const Feature* g = part.find(i)) c = std::min(c, g->confidence);
    f.confidence = c;
  }
  report(prog, 1.f, "Fertig");
  LOGI("cad", "Analyse: %zu Dreiecke, h=%.3f, Rauschen=%.4f, Toleranz=%.3f, %zu Merkmale", nf, h, part.noise, tol, part.features.size());
  return part;
}

int fitSelection(Part& part, const std::vector<int>& faces, Type type) {
  if (faces.size() < 4) throw Error("Bitte eine größere Fläche auswählen.");
  Part work = part;
  if (work.mesh.tag.size() != work.mesh.F.size()) work.mesh.tag.assign(work.mesh.F.size(), -1);
  int id = 0; for (auto& f : work.features) id = std::max(id, f.id + 1);
  for (int f : faces) { if (f < 0 || f >= (int)work.mesh.F.size()) throw Error("Ungültige Auswahl."); work.mesh.tag[f] = id; }
  Topo t = buildTopo(work.mesh);
  FitPts q = regionPoints(work.mesh, t, work.mesh.tag, id, true, 20000);
  if (q.x.size() < 6) q = regionPoints(work.mesh, t, work.mesh.tag, id, false, 20000);
  if (q.x.size() < 4) throw Error("Die Auswahl ist zu klein, um eine Form zu bestimmen.");
  Surf best; double br = 1e300; bool have = false;
  auto attempt = [&](SK k, double penalty) {
    Surf s; double r = 0;
    bool ok = k == SK::Plane ? fitPlane(q, s, &r) : (k == SK::Cyl ? initCyl(q, s) : k == SK::Sphere ? initSphere(q, s) : initCone(q, s)) && refine(q, s, &r);
    if (ok && r * penalty < br) { br = r * penalty; best = s; have = true; }
  };
  switch (type) {
    case Type::Plane: case Type::Rectangle: attempt(SK::Plane, 1); break;
    case Type::Bore: case Type::Shaft: case Type::Fillet: case Type::Circle: case Type::Slot: attempt(SK::Cyl, 1); break;
    case Type::Sphere: attempt(SK::Sphere, 1); break;
    case Type::Cone: attempt(SK::Cone, 1); break;
    default: attempt(SK::Plane, 1); attempt(SK::Cyl, 1.2); attempt(SK::Sphere, 1.25); attempt(SK::Cone, 1.5); break;
  }
  if (!have) throw Error("Zu dieser Auswahl lässt sich die gewünschte Form nicht bestimmen.");
  Feature f; f.id = id; featureFromSurf(best, f);
  f.confidence = 1;
  // leer gewordene Merkmale entfernen
  std::set<int> live(work.mesh.tag.begin(), work.mesh.tag.end());
  work.features.erase(std::remove_if(work.features.begin(), work.features.end(), [&](const Feature& g) { return isSurface(g) && !live.count(g.id); }), work.features.end());
  for (auto& g : work.features) if (isSurface(g)) g.exact = g.exact && std::none_of(faces.begin(), faces.end(), [&](int i) { return part.mesh.tag.size() > (size_t)i && part.mesh.tag[i] == g.id; });
  work.features.push_back(f);
  updateFeatures(work, true);
  if (type == Type::Fillet) { classifyFillets(work); updateFeatures(work, true); }
  part = std::move(work);
  return id;
}
}  // namespace scany::cad
