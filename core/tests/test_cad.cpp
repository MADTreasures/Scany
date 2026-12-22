// Tests der Geometrieerkennung und exakten Rekonstruktion an künstlichen "Scans" (Distanzfunktion -> Netz + Rauschen).
#include "check.h"
#include <algorithm>
#include <cstring>
#include <ctime>
#include <fstream>
#include <map>
#include <random>
#include <set>
#include <unordered_map>
#include "base/parallel.h"
#include "cad/cad.h"
using namespace scany;
using namespace scany::cad;

static std::string outDir() { const char* d = getenv("CADOUT"); return d ? d : "/tmp"; }   // Ausgabeordner für STEP-Prüfdateien
static bool verbose() { return getenv("CADV") != nullptr; }
// ---- Testkörper ------------------------------------------------------------------------------
using Sdf = std::function<double(const Vec3d&)>;
static double smax(double a, double b, double k) { double h = std::max(k - std::fabs(a - b), 0.0); return std::max(a, b) + h * h * 0.25 / k; }
static double smin(double a, double b, double k) { return -smax(-a, -b, k); }
static double box2(double x, double y, double hx, double hy, double r) { double dx = std::fabs(x) - hx + r, dy = std::fabs(y) - hy + r; return std::hypot(std::max(dx, 0.0), std::max(dy, 0.0)) + std::min(std::max(dx, dy), 0.0) - r; }
static double slab(double z, double lo, double hi) { return std::max(lo - z, z - hi); }

/// "Naive surface nets" + Newton auf die Distanzfunktion: gleichmäßiges, scanähnliches Netz
static Mesh meshSdf(const Sdf& f, Vec3d lo, Vec3d hi, double h) {
  int nx = (int)std::ceil((hi.x() - lo.x()) / h) + 1, ny = (int)std::ceil((hi.y() - lo.y()) / h) + 1, nz = (int)std::ceil((hi.z() - lo.z()) / h) + 1;
  std::vector<float> g((size_t)nx * ny * nz);
  auto P = [&](double i, double j, double k) { return Vec3d(lo + Vec3d(i, j, k) * h); };
  auto id = [&](int i, int j, int k) { return ((size_t)k * ny + j) * nx + i; };
  parallelFor(nz, 1, [&](size_t k) { for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) g[id(i, j, (int)k)] = (float)f(P(i, j, k)); });
  Mesh m; std::vector<int> cv(g.size(), -1);
  for (int k = 0; k + 1 < nz; k++) for (int j = 0; j + 1 < ny; j++) for (int i = 0; i + 1 < nx; i++) {
    Vec3d s = Vec3d::Zero(); int n = 0;
    for (int e = 0; e < 12; e++) {
      int ax = e / 4, u = e & 1, v = (e >> 1) & 1; int a[3], b[3]; a[ax] = 0; b[ax] = 1; a[(ax + 1) % 3] = b[(ax + 1) % 3] = u; a[(ax + 2) % 3] = b[(ax + 2) % 3] = v;
      double A = g[id(i + a[0], j + a[1], k + a[2])], B = g[id(i + b[0], j + b[1], k + b[2])];
      if ((A < 0) == (B < 0)) continue;
      double t = A / (A - B); s += P(i + a[0] + t * (b[0] - a[0]), j + a[1] + t * (b[1] - a[1]), k + a[2] + t * (b[2] - a[2])); n++;
    }
    if (!n) continue;
    cv[id(i, j, k)] = (int)m.V.size(); m.V.push_back((s / n).cast<float>());
  }
  parallelFor(m.V.size(), 256, [&](size_t i) {
    Vec3d x = m.V[i].cast<double>();
    for (int it = 0; it < 4; it++) { double d = f(x), e = 1e-4; Vec3d gr((f(x + Vec3d(e, 0, 0)) - f(x - Vec3d(e, 0, 0))), (f(x + Vec3d(0, e, 0)) - f(x - Vec3d(0, e, 0))), (f(x + Vec3d(0, 0, e)) - f(x - Vec3d(0, 0, e)))); gr /= 2 * e; double q = gr.squaredNorm(); if (q < 0.05) break; x -= gr * (d / q); }
    if ((x - m.V[i].cast<double>()).norm() < h) m.V[i] = x.cast<float>();
  });
  auto quad = [&](int a, int b, int c, int d, bool fl) {
    if (a < 0 || b < 0 || c < 0 || d < 0) return;
    if (fl) std::swap(b, d);
    if ((m.V[a] - m.V[c]).norm() < (m.V[b] - m.V[d]).norm()) { m.F.push_back({a, b, c}); m.F.push_back({a, c, d}); } else { m.F.push_back({a, b, d}); m.F.push_back({b, c, d}); } };
  for (int k = 0; k + 1 < nz; k++) for (int j = 0; j + 1 < ny; j++) for (int i = 0; i + 1 < nx; i++) {
    double A = g[id(i, j, k)];
    if (j && k) { double B = g[id(i + 1, j, k)]; if ((A < 0) != (B < 0)) quad(cv[id(i, j - 1, k - 1)], cv[id(i, j, k - 1)], cv[id(i, j, k)], cv[id(i, j - 1, k)], !(A < 0)); }
    if (i && k) { double B = g[id(i, j + 1, k)]; if ((A < 0) != (B < 0)) quad(cv[id(i - 1, j, k - 1)], cv[id(i - 1, j, k)], cv[id(i, j, k)], cv[id(i, j, k - 1)], !(A < 0)); }
    if (i && j) { double B = g[id(i, j, k + 1)]; if ((A < 0) != (B < 0)) quad(cv[id(i - 1, j - 1, k)], cv[id(i, j - 1, k)], cv[id(i, j, k)], cv[id(i - 1, j, k)], !(A < 0)); }
  }
  return m;
}
static void addNoise(Mesh& m, double s, unsigned seed) { std::mt19937 r(seed); std::normal_distribution<float> n(0, (float)s); for (auto& v : m.V) v += Vec3f(n(r), n(r), n(r)); }
static void openBelow(Mesh& m, float z) {
  std::vector<Vec3i> F; for (auto& f : m.F) if ((m.V[f[0]].z() + m.V[f[1]].z() + m.V[f[2]].z()) / 3 > z) F.push_back(f);
  m.F.swap(F); std::vector<int> id(m.V.size(), -1); std::vector<Vec3f> V; for (auto& f : m.F) for (int k = 0; k < 3; k++) { if (id[f[k]] < 0) { id[f[k]] = (int)V.size(); V.push_back(m.V[f[k]]); } f[k] = id[f[k]]; } m.V.swap(V);
}
/// Platte 60x40x10 mit Eckradius 3, Durchgangsbohrung ~7,9, Sackloch 6,1x6, Zapfen 12x8, Langloch 16x5x4, Kuppel R5, Senkbohrung 4,2/45°
static double plateSdf(const Vec3d& p) {
  const double k = 0.5;
  double d = smax(box2(p.x(), p.y(), 30, 20, 3), slab(p.z(), 0, 10), k);
  auto cyl = [&](double x, double y) { return std::hypot(p.x() - x, p.y() - y); };
  d = smin(d, smax(cyl(17, 8) - 6, slab(p.z(), 5, 18), k), k);
  d = smin(d, (p - Vec3d(-20, -10, 10)).norm() - 5, k);
  double an = std::atan2(p.y() - 6, p.x() + 18);
  d = smax(d, -(cyl(-18, 6) - 3.95 - 0.015 * std::cos(3 * an) - 0.01 * std::sin(p.z())), k);
  d = smax(d, -smax(cyl(-2, 10) - 3.05, 4 - p.z(), k), k);
  d = smax(d, -smax(box2(p.x() - 14, p.y() + 10, 8, 2.5, 2.5), 6 - p.z(), k), k);
  double cone = (cyl(-4, -9) - 4.5 - (p.z() - 10)) * std::sqrt(0.5);
  d = smax(d, -smin(cyl(-4, -9) - 2.1, cone, 0.3), k);
  return d;
}
static Mesh plateScan(double h, double noise, bool open, unsigned seed = 1) {
  Mesh m = meshSdf(plateSdf, Vec3d(-31.03, -21.07, -1.01), Vec3d(31.1, 21.1, 19.3), h);
  if (open) openBelow(m, 0.9f);
  addNoise(m, noise, seed); return m;
}
static bool manifold(const Mesh& m, bool closed) {
  std::map<std::pair<int, int>, int> e; for (auto& f : m.F) for (int k = 0; k < 3; k++) if (++e[{f[k], f[(k + 1) % 3]}] > 1) return false;
  if (closed) for (auto& [k, n] : e) if (!e.count({k.second, k.first})) return false;
  return true;
}
static void dump(const Part& p) {
  static const char* nm[] = {"Frei", "Ebene", "Bohrung", "Welle", "Kugel", "Kegel", "Rundung", "Kreis", "Rechteck", "Kante", "Langloch"};
  printf("  Rauschen %.4f Tol %.3f Flaechen %zu\n", p.noise, p.tolerance, p.mesh.F.size());
  for (auto& f : p.features) printf("  %3d %-8s p(%.3f %.3f %.3f) a(%.4f %.4f %.4f) r=%.4f L=%.3f W=%.3f ang=%.2f cov=%.0f A=%.1f rms=%.4f max=%.3f conf=%.2f %s%s%s a=%d b=%d nb=%zu\n", f.id, nm[(int)f.type], f.p.x(), f.p.y(), f.p.z(), f.axis.x(), f.axis.y(), f.axis.z(), f.radius, f.length, f.width, f.angle, f.coverage, f.area, f.rms, f.maxDev, f.confidence, f.concave ? "konkav " : "", f.through ? "durch " : "", f.exact ? "exakt" : "", f.a, f.b, f.neighbors.size());
}
static const Feature* must(const Feature* f) { if (!f) throw std::runtime_error("Form im Testteil nicht erkannt"); return f; }
static const Feature* nearest(const Part& p, Type t, const Vec3d& x, double maxXY = 1.0) {
  const Feature* b = nullptr; double bd = maxXY; for (auto& f : p.features) if (f.type == t) { double d = std::hypot(f.p.x() - x.x(), f.p.y() - x.y()); if (d < bd) { bd = d; b = &f; } } return b;
}
static void writeStl(const Mesh& m, const char* path) { std::ofstream o(path, std::ios::binary); char hd[80] = {0}; o.write(hd, 80); uint32_t n = (uint32_t)m.F.size(); o.write((char*)&n, 4); for (auto& f : m.F) { float b[12] = {0}; for (int k = 0; k < 3; k++) memcpy(b + 3 + 3 * k, m.V[f[k]].data(), 12); o.write((char*)b, 48); uint16_t z = 0; o.write((char*)&z, 2); } }

TEST(analyze_plate) {
  for (int c = 0; c < 4; c++) {
    if (getenv("CADC") && atoi(getenv("CADC")) != c) continue;
    double noise = c == 0 ? 0.02 : c == 1 ? 0.05 : c == 2 ? 0.08 : 0.0; bool open = c == 1;
    Mesh m = plateScan(c == 2 ? 0.45 : 0.4, noise, open);
    auto t0 = std::chrono::steady_clock::now();
    Part p = analyze(m);
    printf("  Rauschen %.2f offen %d: %zu Dreiecke, %.2f s\n", noise, open, m.F.size(), std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    if (verbose()) dump(p);
    auto* b = nearest(p, Type::Bore, Vec3d(-18, 6, 0));
    CHECK(b); if (b) { CHECK_NEAR(b->radius, 3.95, 0.02); CHECK(b->through); CHECK(std::fabs(b->axis.z()) > 0.9999); CHECK(b->coverage > 350); }
    auto* s = nearest(p, Type::Bore, Vec3d(-2, 10, 0));
    CHECK(s); if (s) { CHECK_NEAR(s->radius, 3.05, 0.02); CHECK(!s->through); CHECK_NEAR(s->length, 6, 0.1); CHECK(s->axis.z() < -0.999); CHECK_NEAR(s->p.z(), 10, 0.1); }
    auto* w = nearest(p, Type::Shaft, Vec3d(17, 8, 0));
    CHECK(w); if (w) { CHECK_NEAR(w->radius, 6, 0.02); CHECK_NEAR(w->length, 8, 0.1); }
    auto* k = nearest(p, Type::Sphere, Vec3d(-20, -10, 0));
    CHECK(k); if (k) CHECK_NEAR(k->radius, 5, 0.03);
    auto* q = nearest(p, Type::Bore, Vec3d(-4, -9, 0));
    CHECK(q); if (q) CHECK_NEAR(q->radius, 2.1, 0.02);
    auto* co = nearest(p, Type::Cone, Vec3d(-4, -9, 0));
    CHECK(co); if (co) CHECK_NEAR(co->angle, 45, 1.6);
    auto* sl = nearest(p, Type::Slot, Vec3d(14, -10, 0));
    CHECK(sl); if (sl) { CHECK_NEAR(sl->length, 16, 0.1); CHECK_NEAR(sl->width, 5, 0.06); }
    int fil = 0, pl = 0; for (auto& f : p.features) { if (f.type == Type::Fillet) { fil++; CHECK_NEAR(f.radius, 3, 0.15); } pl += f.type == Type::Plane; }
    CHECK(fil == 4); CHECK(pl == (open ? 10 : 11) - 0 || pl == (open ? 9 : 10));
  }
}

// ---- Prüfungen des Netzes ----
struct Wall { double maxErr = 0; int n = 0; };
static Wall wallError(const Part& p, int id) {     // Abstand aller Wandpunkte vom Sollradius
  Wall w; const Feature* f = p.find(id); if (!f) return {1e9, 0};
  for (size_t i = 0; i < p.mesh.F.size(); i++) if (p.mesh.tag[i] == id) for (int k = 0; k < 3; k++) { Vec3d d = p.mesh.V[p.mesh.F[i][k]].cast<double>() - f->p; d -= f->axis * d.dot(f->axis); w.maxErr = std::max(w.maxErr, std::fabs(d.norm() - f->radius)); w.n++; }
  return w;
}
static int badTriangles(const Mesh& m, double minArea = 1e-7) { int n = 0; for (auto& f : m.F) { Vec3d a = m.V[f[0]].cast<double>(), b = m.V[f[1]].cast<double>(), c = m.V[f[2]].cast<double>(); if (0.5 * (b - a).cross(c - a).norm() < minArea) n++; } return n; }
/// Dreiecke, deren Normale der Sollnormalen ihrer Fläche widerspricht
static int flipped(const Part& p, bool exactOnly = true) {
  int n = 0; for (size_t i = 0; i < p.mesh.F.size(); i++) { const Feature* f = p.find(p.mesh.tag[i]); if (!f || (exactOnly && !f->exact)) continue; auto& t = p.mesh.F[i]; Vec3d a = p.mesh.V[t[0]].cast<double>(), b = p.mesh.V[t[1]].cast<double>(), c = p.mesh.V[t[2]].cast<double>(), nn = (b - a).cross(c - a).normalized(), g = (a + b + c) / 3, s;
    if (f->type == Type::Plane) s = f->axis; else { Vec3d d = g - f->p; if (f->type != Type::Sphere) d -= f->axis * d.dot(f->axis); s = d.normalized(); if (f->type == Type::Cone) { double al = f->angle * M_PI / 180; s = s * std::cos(al) - f->axis * std::sin(al); } s *= f->concave ? -1 : 1; }
    if (nn.dot(s) < 0.3) { n++; if (verbose() && n < 6) printf("   umgeklappt: Merkmal %d Typ %d bei (%.3f %.3f %.3f) Flaeche %.2e n %.2f\n", f->id, (int)f->type, g.x(), g.y(), g.z(), 0.5 * (b - a).cross(c - a).norm(), nn.dot(s)); } } return n; }
static double volume(const Mesh& m) { double v = 0; for (auto& f : m.F) v += m.V[f[0]].cast<double>().dot(m.V[f[1]].cast<double>().cross(m.V[f[2]].cast<double>())) / 6; return v; }
static void checkMesh(const Part& p, bool closed) { CHECK(manifold(p.mesh, closed)); CHECK(badTriangles(p.mesh) == 0); CHECK(flipped(p) == 0); CHECK(p.mesh.tag.size() == p.mesh.F.size()); std::set<int> t(p.mesh.tag.begin(), p.mesh.tag.end()); for (int i : t) CHECK(i == -1 || p.find(i)); }
/// Größte Bewegung der Oberfläche außerhalb eines Umkreises um die Bohrung: jeder neue Punkt muss nahe an einem alten liegen
static double surroundingShift(const Mesh& a, const Mesh& b, const Vec3d& c, double r) {
  std::set<std::array<float, 3>> old; for (auto& v : a.V) old.insert({v.x(), v.y(), v.z()}); double miss = 0, tot = 0;
  for (auto& v : b.V) if (std::hypot(v.x() - c.x(), v.y() - c.y()) > r) { tot++; miss += !old.count({v.x(), v.y(), v.z()}); } return miss / std::max(tot, 1.0); }

TEST(bore_to_exact_8mm) {
  for (int c = 0; c < 3; c++) {
    bool open = c != 0; double noise = c == 2 ? 0.08 : 0.05; Mesh m = plateScan(0.4, noise, open, 7 + c);
    m.C.assign(m.V.size(), Rgba{200, 100, 50, 255});
    Part p = analyze(m); const Feature* b = nearest(p, Type::Bore, Vec3d(-18, 6, 0)); CHECK(b); if (!b) continue; int id = b->id;
    for (double d : {8.0, 12.0, 5.0}) {
      Part q = p; auto t0 = std::chrono::steady_clock::now(); Edit e; e.diameter = d; edit(q, id, e);
      double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      const Feature* f = q.find(id); CHECK(f && f->type == Type::Bore && f->exact); if (!f) continue;
      CHECK(f->radius == d / 2); CHECK(f->through); Wall w = wallError(q, id); CHECK(w.n > 500); CHECK(w.maxErr < 1e-5);
      checkMesh(q, !open); CHECK(q.mesh.C.size() == q.mesh.V.size()); CHECK(q.mesh.C[q.mesh.C.size() - 1][0] == 200);
      double sh = surroundingShift(p.mesh, q.mesh, Vec3d(-18, 6, 0), std::max(d / 2, 3.95) + 2.5); CHECK(sh < 1e-9);
      // Ränder exakt kreisförmig: Punkte, die Wand und Ebene teilen, liegen auf r und in einer Ebene
      double z0 = 1e9, z1 = -1e9, zz0 = 1e9, zz1 = -1e9; std::set<int> wv; for (size_t i = 0; i < q.mesh.F.size(); i++) if (q.mesh.tag[i] == id) for (int k = 0; k < 3; k++) wv.insert(q.mesh.F[i][k]);
      double lo = 1e9, hi = -1e9; for (int v : wv) { double h = (q.mesh.V[v].cast<double>() - f->p).dot(f->axis); lo = std::min(lo, h); hi = std::max(hi, h); }
      std::set<int> rim; { std::map<std::pair<int, int>, int> ed; for (size_t i = 0; i < q.mesh.F.size(); i++) if (q.mesh.tag[i] == id) for (int k = 0; k < 3; k++) ed[{q.mesh.F[i][k], q.mesh.F[i][(k + 1) % 3]}] = 1; for (auto& [k, n] : ed) if (!ed.count({k.second, k.first})) { rim.insert(k.first); rim.insert(k.second); } }
      for (int v : rim) { double h = (q.mesh.V[v].cast<double>() - f->p).dot(f->axis); if (h < 0.5 * (lo + hi)) { z0 = std::min(z0, h); z1 = std::max(z1, h); } else { zz0 = std::min(zz0, h); zz1 = std::max(zz1, h); } }
      CHECK(z1 - z0 < 5e-3); CHECK(zz1 - zz0 < 5e-3); CHECK(rim.size() >= 192);
      printf("  %s Rauschen %.2f: %.1f mm -> r-Fehler max %.2e, Randebenheit %.1e/%.1e, Rand %zu Punkte, %.2f s\n", open ? "offen      " : "geschlossen", noise, d, w.maxErr, z1 - z0, zz1 - zz0, rim.size(), s);
    }
  }
}
static double surfaceError(const Part& p, bool exactOnly = true) {   // größter Abstand der Punkte exakter Flächen von ihrer Sollform
  double e = 0; for (size_t i = 0; i < p.mesh.F.size(); i++) { const Feature* f = p.find(p.mesh.tag[i]); if (!f || (exactOnly && !f->exact)) continue; for (int k = 0; k < 3; k++) { Vec3d d = p.mesh.V[p.mesh.F[i][k]].cast<double>() - f->p; double s = d.dot(f->axis), r = (d - f->axis * s).norm(), q = 0;
    if (f->type == Type::Plane) q = s; else if (f->type == Type::Sphere) q = d.norm() - f->radius; else if (f->type == Type::Cone) q = (r - f->radius) * std::cos(f->angle * M_PI / 180) - s * std::sin(f->angle * M_PI / 180); else q = r - f->radius; e = std::max(e, std::fabs(q)); } } return e; }
static double plateVolume(double zb = 0) {     // Sollvolumen der scharfkantigen Platte
  double A = 60 * 40 - (4 - M_PI) * 9, v = A * (10 - zb); v -= M_PI * 3.95 * 3.95 * (10 - zb); v -= M_PI * 3.05 * 3.05 * 6; v += M_PI * 36 * 8; v += 2.0 / 3 * M_PI * 125; v -= (11 * 5 + M_PI * 6.25) * 4;
  v -= M_PI * 2.1 * 2.1 * (7.6 - zb) + M_PI * 2.4 / 3 * (4.5 * 4.5 + 4.5 * 2.1 + 2.1 * 2.1); return v; }

TEST(correct_plate) {
  for (int c = 0; c < 4; c++) {
    if (getenv("CADC") && atoi(getenv("CADC")) != c) continue;
    double noise = c == 0 ? 0.02 : c == 1 ? 0.05 : c == 2 ? 0.08 : 0.05; bool open = c == 1 || c == 2; Part p = analyze(plateScan(0.4, noise, open, 20 + c));
    CorrectOptions o; o.roundDimensions = c == 3; auto t0 = std::chrono::steady_clock::now(); correct(p, o); double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    int ex = 0, all = 0; for (auto& f : p.features) if ((int)f.type >= 1 && (int)f.type <= 6) { all++; ex += f.exact; }
    double err = surfaceError(p); size_t fr = 0; for (int t : p.mesh.tag) fr += t < 0;
    double V = open ? 0 : volume(p.mesh);
    printf("  Rauschen %.2f offen %d: %d/%d exakt, Abweichung max %.1e, frei %zu von %zu, Volumen %.2f (Soll %.2f), %.2f s\n", noise, open, ex, all, err, fr, p.mesh.F.size(), V, plateVolume(), s);
    CHECK(ex == all); CHECK(err < 1e-4); CHECK(fr == 0); checkMesh(p, !open); if (!open) CHECK_NEAR(V, plateVolume(), 0.005 * plateVolume());
    if (verbose()) dump(p);
    if (c == 3) { auto* b = nearest(p, Type::Bore, Vec3d(-18, 6, 0)); CHECK(b); if (b) CHECK_NEAR(b->radius, 3.95, 0.051); }
  }
}
TEST(step_export) {
  for (int c = 0; c < 4; c++) {
    if (getenv("CADC") && atoi(getenv("CADC")) != c) continue;
    bool open = c == 1 || c == 3; Part p = analyze(plateScan(0.4, 0.04, open, 30 + c)); const Feature* b = nearest(p, Type::Bore, Vec3d(-18, 6, 0)); CHECK(b); if (!b) continue;
    int id = b->id; Edit e; e.diameter = 8; edit(p, id, e);
    std::string f = outDir() + "/cad_test_" + std::to_string(c) + ".step"; auto t0 = std::chrono::steady_clock::now(); StepReport r = exportStep(f, p, "Prüfteil Ä'1");
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::ifstream in(f); std::string txt((std::istreambuf_iterator<char>(in)), {}); bool r4 = false; size_t q = 0; while ((q = txt.find("CYLINDRICAL_SURFACE", q)) != std::string::npos) { size_t k = txt.find(')', q); if (txt.substr(k - 3, 3) == ",4.") r4 = true; q = k; }
    CHECK(r4); CHECK(r.solid == !open); CHECK(r.facets == 0); CHECK(r.cylinders >= 12); CHECK(r.spheres >= 1); CHECK(r.cones == 2); CHECK(txt.find(open ? "SHELL_BASED_SURFACE_MODEL" : "MANIFOLD_SOLID_BREP") != std::string::npos);
    printf("  %s: E%d Z%d K%d S%d F%d solid %d, %zu kB, %.2f s, %s\n", f.c_str(), r.planes, r.cylinders, r.cones, r.spheres, r.facets, r.solid, txt.size() / 1024, s, r.note.c_str());
  }
}
static Part& cleanPart(bool open = false) {      // einmal erkannt und korrigiert, danach je Test kopiert
  static std::map<bool, Part> c; auto it = c.find(open); if (it != c.end()) return it->second;
  Part p = analyze(plateScan(0.4, 0.04, open, 50)); CorrectOptions o; o.roundDimensions = true; correct(p, o); return c[open] = p; }
static Part& rawPart(bool open = false) { static std::map<bool, Part> c; auto it = c.find(open); if (it != c.end()) return it->second; return c[open] = analyze(plateScan(0.4, 0.05, open, 51)); }
static const Feature* planeAt(const Part& p, const Vec3d& n, double d, double tol = 0.3) { const Feature* b = nullptr; for (auto& f : p.features) if (f.type == Type::Plane && f.axis.dot(n) > 0.99 && std::fabs(f.p.dot(n) - d) < tol && (!b || f.area > b->area)) b = &f; return b; }
static void runEdit(const char* what, Part p, const std::function<int(Part&)>& fn, const std::function<void(const Part&, int)>& chk, bool closed) {
  if (getenv("CADE") && !strstr(what, getenv("CADE"))) return;
  fflush(stdout); setvbuf(stdout, nullptr, _IOLBF, 0);
  auto t0 = std::chrono::steady_clock::now(); int before = chk::fails(), id = -1;
  try { id = fn(p); checkMesh(p, closed); double e = surfaceError(p); CHECK(e < 1e-4); chk(p, id);
    if (getenv("CADOUT")) { static int n = 0; char b[64]; snprintf(b, sizeof b, "/cad_edit_%03d.step", n++); StepReport r = exportStep(outDir() + b, p, what); printf("   %s E%d Z%d K%d S%d F%d V=%.3f %s\n", b, r.planes, r.cylinders, r.cones, r.spheres, r.facets, volume(p.mesh), r.note.c_str()); CHECK(r.solid == closed); } } catch (const std::exception& e) { chk::fails()++; printf("  AUSNAHME: %s\n", e.what()); }
  printf("  %-42s %s (%.2f s)\n", what, chk::fails() == before ? "ok" : "FEHLER", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()); }
static Edit ed(double Edit::*m, double v) { Edit e; e.*m = v; return e; }

TEST(edits) {
  for (int mode = 0; mode < 4; mode++) {      // CADFULL=1: auch korrigiert+offen und roh+geschlossen
    if (!getenv("CADFULL") && mode != 0 && mode != 3) continue;
    bool open = mode & 1, raw = mode & 2; const Part& P = raw ? rawPart(open) : cleanPart(open); printf(" %s, %s\n", raw ? "roh" : "korrigiert", open ? "offen" : "geschlossen"); double V0 = open ? 0 : volume(P.mesh); bool cl = !open; if (getenv("CADDUMP")) dump(P);
    auto dV = [&](const Part& p, double soll, double tol) { if (cl) CHECK_NEAR(volume(p.mesh) - V0, soll, tol); };
    double r1 = must(nearest(P, Type::Bore, Vec3d(-18, 6, 0)))->radius; double H = 10; double vt = raw ? 30 : 1.5;   // roh: verrundete Scan-Kanten werden scharf, das ändert das Volumen etwas
    runEdit("Bohrung verschieben", P, [&](Part& p) { int id = must(nearest(p, Type::Bore, Vec3d(-18, 6, 0)))->id; Edit e; e.move = Vec3d(2, 1.5, 0); edit(p, id, e); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact); if (f) { CHECK_NEAR(f->p.x(), -16, 0.02); CHECK_NEAR(f->p.y(), 7.5, 0.02); CHECK(wallError(p, id).maxErr < 1e-5); } dV(p, 0, vt); }, cl);
    runEdit("Bohrung weit verschieben", P, [&](Part& p) { int id = must(nearest(p, Type::Bore, Vec3d(-18, 6, 0)))->id; Edit e; e.move = Vec3d(8, -8, 0); e.diameter = 6; edit(p, id, e); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact); if (f) { CHECK_NEAR(f->p.x(), -10, 0.02); CHECK(f->radius == 3); } dV(p, M_PI * (r1 * r1 - 9) * H, vt); }, cl);
    runEdit("Sackloch Durchmesser+Tiefe", P, [&](Part& p) { int id = must(nearest(p, Type::Bore, Vec3d(-2, 10, 0)))->id; Edit e; e.diameter = 6.5; e.length = 7; edit(p, id, e); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact && f->radius == 3.25); if (f) CHECK_NEAR(f->length, 7, 1e-4); }, cl);
    runEdit("Zapfen Durchmesser", P, [&](Part& p) { int id = must(nearest(p, Type::Shaft, Vec3d(17, 8, 0)))->id; edit(p, id, ed(&Edit::diameter, 14)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact && f->radius == 7); }, cl);
    runEdit("Zapfen Höhe", P, [&](Part& p) { int id = must(nearest(p, Type::Shaft, Vec3d(17, 8, 0)))->id; edit(p, id, ed(&Edit::length, 5)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact); if (f) CHECK_NEAR(f->length, 5, 1e-4); dV(p, -M_PI * 36 * 3, vt); }, cl);
    runEdit("Kuppelradius", P, [&](Part& p) { int id = must(nearest(p, Type::Sphere, Vec3d(-20, -10, 0)))->id; edit(p, id, ed(&Edit::diameter, 11)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact && f->radius == 5.5); dV(p, 2.0 / 3 * M_PI * (std::pow(5.5, 3) - 125), vt); }, cl);
    runEdit("Kegelwinkel", P, [&](Part& p) { int id = must(nearest(p, Type::Cone, Vec3d(-4, -9, 0)))->id; edit(p, id, ed(&Edit::angle, 40)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact && f->angle == 40); }, cl);
    runEdit("Oberseite versetzen +2", P, [&](Part& p) { int id = must(planeAt(p, Vec3d(0, 0, 1), 10))->id; edit(p, id, ed(&Edit::offset, 2)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact); if (f) CHECK_NEAR(f->p.z(), 12, 0.02); }, cl);
    runEdit("Seite versetzen -1 (mit Rundungen)", P, [&](Part& p) { int id = must(planeAt(p, Vec3d(1, 0, 0), 30))->id; edit(p, id, ed(&Edit::offset, -1)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact); if (f) CHECK_NEAR(f->p.x(), 29, 0.02); dV(p, -40 * H, vt); }, cl);
    runEdit("Rundung r=5", P, [&](Part& p) { int id = must(nearest(p, Type::Fillet, Vec3d(27, 17, 0)))->id; edit(p, id, ed(&Edit::radius, 5)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact && f->radius == 5); dV(p, -(1 - M_PI / 4) * (25 - 9) * H, vt); }, cl);
    runEdit("Rundung entfernen", P, [&](Part& p) { int id = must(nearest(p, Type::Fillet, Vec3d(-27, 17, 0)))->id; removeFeature(p, id); return id; }, [&](const Part& p, int id) { CHECK(!p.find(id)); dV(p, (1 - M_PI / 4) * 9 * H, vt); }, cl);
    runEdit("Langloch 18x6", P, [&](Part& p) { int id = must(nearest(p, Type::Slot, Vec3d(14, -10, 0)))->id; Edit e; e.length = 18; e.width = 6; edit(p, id, e); return id; }, [&](const Part& p, int id) { auto* f = nearest(p, Type::Slot, Vec3d(14, -10, 0)); CHECK(f); if (f) { CHECK_NEAR(f->length, 18, 1e-4); CHECK_NEAR(f->width, 6, 1e-4); } dV(p, -4 * (12 * 6 + M_PI * 9 - 11 * 5 - M_PI * 6.25), vt); }, cl);
    runEdit("Rechteck 58 lang", P, [&](Part& p) { const Feature* q = nullptr; for (auto& f : p.features) if (f.type == Type::Rectangle && f.p.z() > 5) q = &f; CHECK(q); if (!q) return -1; int id = q->id; edit(p, id, ed(&Edit::length, 58)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f); if (f) CHECK_NEAR(f->length, 58, 1e-4); dV(p, -2 * 40 * H, vt); }, cl);
    runEdit("Kante 89 Grad", P, [&](Part& p) { const Feature* q = nullptr; for (auto& f : p.features) if (f.type == Type::Edge && f.p.z() > 9 && f.length > 30 && f.length < 45) q = &f; CHECK(q); if (!q) return -1; int id = q->id; if (verbose()) { printf("   Kante %d (%.2f %.2f %.2f) a %d b %d Winkel %.2f\n", id, q->p.x(), q->p.y(), q->p.z(), q->a, q->b, q->angle); dump(p); } edit(p, id, ed(&Edit::angle, 89)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f); if (f) CHECK_NEAR(f->angle, 89, 1e-3); }, cl);
    runEdit("Bohrung entfernen", P, [&](Part& p) { int id = must(nearest(p, Type::Bore, Vec3d(-18, 6, 0)))->id; removeFeature(p, id); return id; }, [&](const Part& p, int id) { CHECK(!p.find(id)); dV(p, M_PI * r1 * r1 * H, vt); }, cl);
    runEdit("Sackloch entfernen", P, [&](Part& p) { int id = must(nearest(p, Type::Bore, Vec3d(-2, 10, 0)))->id; removeFeature(p, id); return id; }, [&](const Part& p, int id) { CHECK(!p.find(id)); dV(p, M_PI * 3.05 * 3.05 * 6, vt); }, cl);
    runEdit("Zapfen entfernen", P, [&](Part& p) { int id = must(nearest(p, Type::Shaft, Vec3d(17, 8, 0)))->id; removeFeature(p, id); return id; }, [&](const Part& p, int id) { CHECK(!p.find(id)); dV(p, -M_PI * 36 * 8, vt); }, cl);
    runEdit("Langloch entfernen", P, [&](Part& p) { int id = must(nearest(p, Type::Slot, Vec3d(14, -10, 0)))->id; removeFeature(p, id); return id; }, [&](const Part& p, int id) { CHECK(!nearest(p, Type::Slot, Vec3d(14, -10, 0))); dV(p, 4 * (11 * 5 + M_PI * 6.25), vt); }, cl);
    runEdit("Kuppel entfernen", P, [&](Part& p) { int id = must(nearest(p, Type::Sphere, Vec3d(-20, -10, 0)))->id; removeFeature(p, id); return id; }, [&](const Part& p, int id) { CHECK(!p.find(id)); dV(p, -2.0 / 3 * M_PI * 125, vt); }, cl);
    runEdit("Senkung entfernen", P, [&](Part& p) { int id = must(nearest(p, Type::Cone, Vec3d(-4, -9, 0)))->id; removeFeature(p, id); return id; }, [&](const Part& p, int id) { CHECK(!p.find(id)); }, cl);
    runEdit("Bohrung bricht seitlich aus (Boolesch)", P, [&](Part& p) { int id = must(nearest(p, Type::Bore, Vec3d(-2, 10, 0)))->id; Edit e; e.move = Vec3d(0, 8, 0); edit(p, id, e); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f); if (f) CHECK_NEAR(f->p.y(), 18, 0.05); }, cl);
    runEdit("Neue Bohrung durchgehend", P, [&](Part& p) { addBore(p, Vec3d(5, 3, 10), Vec3d(0, 0, 1), 5, 0); return 0; }, [&](const Part& p, int) { auto* f = nearest(p, Type::Bore, Vec3d(5, 3, 0)); CHECK(f && f->exact && f->through); if (f) CHECK_NEAR(f->radius, 2.5, 1e-9); dV(p, -M_PI * 6.25 * H, vt); }, cl);
    runEdit("Neues Sackloch", P, [&](Part& p) { addBore(p, Vec3d(5, 3, 10), Vec3d(0, 0, 1), 4, 5); return 0; }, [&](const Part& p, int) { auto* f = nearest(p, Type::Bore, Vec3d(5, 3, 0)); CHECK(f && f->exact && !f->through); if (f) CHECK_NEAR(f->length, 5, 1e-3); dV(p, -M_PI * 4 * 5, vt); }, cl);
    runEdit("Neuer Zapfen", P, [&](Part& p) { addShaft(p, Vec3d(6, 4, 10), Vec3d(0, 0, 1), 5, 7); return 0; }, [&](const Part& p, int) { auto* f = nearest(p, Type::Shaft, Vec3d(6, 4, 0)); CHECK(f && f->exact); if (f) CHECK_NEAR(f->length, 7, 1e-3); dV(p, M_PI * 6.25 * 7, vt); }, cl);
    runEdit("Neuer Quader", P, [&](Part& p) { addBox(p, Vec3d(5, 3, 10), Vec3d(0, 0, 1), Vec3d(1, 0, 0), 6, 4, 5); return 0; }, [&](const Part& p, int) { dV(p, 120, vt); CHECK(planeAt(p, Vec3d(0, 0, 1), 15)); }, cl);
    runEdit("Neue Tasche", P, [&](Part& p) { addBox(p, Vec3d(5, 3, 10), Vec3d(0, 0, 1), Vec3d(1, 1, 0), 6, 4, -5); return 0; }, [&](const Part& p, int) { dV(p, -120, vt); CHECK(planeAt(p, Vec3d(0, 0, 1), 5)); }, cl);
    runEdit("Achsabstand 20", P, [&](Part& p) { int a = must(nearest(p, Type::Bore, Vec3d(-2, 10, 0)))->id, b = must(nearest(p, Type::Bore, Vec3d(-18, 6, 0)))->id; setDistance(p, a, b, 18); return b; }, [&](const Part& p, int id) { auto *a = nearest(p, Type::Bore, Vec3d(-2, 10, 0)), *b = p.find(id); CHECK(a && b); if (a && b) { Vec3d d = b->p - a->p; d -= a->axis * d.dot(a->axis); CHECK_NEAR(d.norm(), 18, 1e-6); } }, cl);
    runEdit("Ebenenabstand 59", P, [&](Part& p) { int a = must(planeAt(p, Vec3d(1, 0, 0), 30))->id, b = must(planeAt(p, Vec3d(-1, 0, 0), 30))->id; setDistance(p, a, b, 59); return b; }, [&](const Part& p, int id) { auto *a = planeAt(p, Vec3d(1, 0, 0), 30), *b = p.find(id); CHECK(a && b); if (a && b) CHECK_NEAR(std::fabs((a->p - b->p).dot(a->axis)), 59, 1e-5); }, cl);
    runEdit("Bohrung rechtwinklig ausrichten", P, [&](Part& p) { int id = must(nearest(p, Type::Bore, Vec3d(-18, 6, 0)))->id; Edit e; e.alignTo = must(planeAt(p, Vec3d(0, 0, 1), 10))->id; edit(p, id, e); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f); if (f) CHECK(std::fabs(f->axis.dot(must(planeAt(p, Vec3d(0, 0, 1), 10))->axis)) > 1 - 1e-12); }, cl);
  }
}
TEST(relations_and_dimensions) {
  CHECK_NEAR(suggestDimension(7.94, 0.05), 8.0, 1e-12); CHECK_NEAR(suggestDimension(7.91, 0.01), 7.9, 1e-12); CHECK_NEAR(suggestDimension(24.97, 0.05), 25.0, 1e-12); CHECK_NEAR(suggestDimension(3.3, 0.02), 3.3, 1e-12); CHECK_NEAR(suggestDimension(12.52, 0.03), 12.5, 1e-12);
  const Part& p = rawPart(false); auto r = findRelations(p, 1.5, 0.15); CHECK(!r.empty());
  if (verbose()) for (auto& q : r) printf("   Beziehung %d: %d-%d Wert %.3f\n", (int)q.type, q.a, q.b, q.value);
  const Feature *t = planeAt(p, Vec3d(0, 0, 1), 10), *b = planeAt(p, Vec3d(0, 0, -1), 0), *bo = nearest(p, Type::Bore, Vec3d(-18, 6, 0)), *c = nearest(p, Type::Cone, Vec3d(-4, -9, 0)), *cb = nearest(p, Type::Bore, Vec3d(-4, -9, 0));
  CHECK(t && b && bo && c && cb); if (!(t && b && bo && c && cb)) return;
  auto has = [&](int x, int y, auto ty) { for (auto& q : r) if (q.type == ty && std::minmax(q.a, q.b) == std::minmax(x, y)) return true; return false; };
  CHECK(has(t->id, b->id, RelType::Parallel)); CHECK(has(t->id, bo->id, RelType::Perpendicular)); CHECK(has(c->id, cb->id, RelType::Coaxial));
}
TEST(errors_leave_part_unchanged) {
  const Part& P = cleanPart(false); Part p = P; auto same = [&] { bool s = p.mesh.V.size() == P.mesh.V.size() && p.mesh.F.size() == P.mesh.F.size() && p.features.size() == P.features.size(); for (size_t i = 0; s && i < p.mesh.V.size(); i++) s = p.mesh.V[i] == P.mesh.V[i]; for (size_t i = 0; s && i < p.features.size(); i++) s = p.features[i].radius == P.features[i].radius && p.features[i].p == P.features[i].p; return s; };
  int bo = must(nearest(p, Type::Bore, Vec3d(-18, 6, 0)))->id, top = must(planeAt(p, Vec3d(0, 0, 1), 10))->id; int n = 0;
  auto bad = [&](const char* w, const std::function<void()>& f) { try { f(); printf("  %s: kein Fehler gemeldet\n", w); CHECK(false); } catch (const std::exception& e) { n++; if (verbose()) printf("   %s: %s\n", w, e.what()); } CHECK(same()); };
  bad("Tiefe Durchgang", [&] { edit(p, bo, ed(&Edit::length, 5)); }); bad("negativ", [&] { edit(p, bo, ed(&Edit::diameter, -1)); }); bad("riesig", [&] { edit(p, bo, ed(&Edit::diameter, 500)); });
  bad("Winkel an Ebene", [&] { edit(p, top, ed(&Edit::angle, 30)); }); bad("nichts", [&] { edit(p, bo, Edit()); }); bad("fehlend", [&] { edit(p, 9999, ed(&Edit::diameter, 5)); }); bad("Ebene entfernen", [&] { removeFeature(p, top); });
  bad("Oberseite unter Boden", [&] { edit(p, top, ed(&Edit::offset, -20)); }); bad("Bohrung daneben", [&] { addBore(p, Vec3d(500, 0, 10), Vec3d(0, 0, 1), 5, 0); }); bad("Abbruch", [&] { edit(p, bo, ed(&Edit::diameter, 9), [](float, const char*) { return false; }); });
}
TEST(fit_selection) {
  const Part& P = rawPart(false); Part p = P; std::vector<int> sel; for (size_t i = 0; i < p.mesh.F.size(); i++) { auto& f = p.mesh.F[i]; Vec3d c = (p.mesh.V[f[0]] + p.mesh.V[f[1]] + p.mesh.V[f[2]]).cast<double>() / 3; if (std::hypot(c.x() + 18, c.y() - 6) < 4.2 && c.z() > 2 && c.z() < 8) sel.push_back((int)i); }
  for (Type t : {Type::Freeform, Type::Bore}) { Part q = P; int id = fitSelection(q, sel, t); auto* f = q.find(id); CHECK(f && f->type == Type::Bore); if (f) CHECK_NEAR(f->radius, 3.95, 0.02); }
}
static double softBlob(const Vec3d& p) {     // Freiformkörper mit ebener Unterseite, Bohrung mündet in die Freiform
  double r = 14 + 1.6 * std::sin(0.35 * p.x()) + 1.3 * std::cos(0.3 * p.y() + 0.5), d = (Vec3d(p.x() / 1.4, p.y(), p.z() * 1.2).norm() - r) * 0.7; d = std::max(d, -p.z() - 1); return std::max(d, 1.0 - std::hypot(p.x() - 3, p.y() - 2)); }
TEST(freeform_neighbourhood) {
  Mesh m = meshSdf(softBlob, Vec3d(-26, -20, -3), Vec3d(26, 20, 18), 0.35); std::mt19937 g(5); std::normal_distribution<float> nd(0, 0.03f); for (auto& v : m.V) v += Vec3f(nd(g), nd(g), nd(g));
  Part p = analyze(m); if (verbose()) dump(p); const Feature* b = nearest(p, Type::Bore, Vec3d(3, 2, 0)); CHECK(b); if (!b) return; CHECK_NEAR(b->radius, 1.0, 0.03);
  double ff = 0; for (int t : p.mesh.tag) ff += t < 0; CHECK(ff > 0.4 * p.mesh.F.size()); int id = b->id;
  for (double d : {2.0, 3.0, 1.6}) { Part q = p; edit(q, id, ed(&Edit::diameter, d)); checkMesh(q, true); CHECK(wallError(q, id).maxErr < 1e-5); CHECK(q.find(id)->radius == d / 2); if (d == 2.0) { StepReport r = exportStep(outDir() + "/cad_test_frei.step", q, "Freiform", 3000); printf("  Freiform-STEP: E%d Z%d F%d solid %d %s\n", r.planes, r.cylinders, r.facets, r.solid, r.note.c_str()); CHECK(r.solid); CHECK(r.cylinders >= 2); CHECK(r.facets > 100 && r.facets <= 3300); } }
  Part q = p; correct(q, {}); checkMesh(q, true);
}
TEST(follow_up_edits) {
  for (bool raw : {false, true}) {
    const Part& P = raw ? rawPart(false) : cleanPart(false); double V0 = volume(P.mesh), vt = raw ? 30 : 1.5; printf(" %s\n", raw ? "roh" : "korrigiert");
    runEdit("Kreis antippen -> 8 mm", P, [&](Part& p) { const Feature* c = nullptr; for (auto& f : p.features) if (f.type == Type::Circle && f.p.z() > 9 && std::hypot(f.p.x() + 18, f.p.y() - 6) < 0.3) c = &f; CHECK(c); if (!c) return -1; int b = c->b; edit(p, c->id, ed(&Edit::diameter, 8)); return b; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->radius == 4 && f->exact); CHECK(wallError(p, id).maxErr < 1e-5); }, true);
    auto rect = [](const Part& p) { const Feature* q = nullptr; for (auto& f : p.features) if (f.type == Type::Rectangle && f.concave && f.p.z() > 9) q = &f; return q; };
    Part q = P;
    runEdit("Tasche 6x4 -> 8x5", P, [&](Part& p) { addBox(p, Vec3d(5, 3, 10), Vec3d(0, 0, 1), Vec3d(1, 0, 0), 6, 4, -5); auto* r = rect(p); CHECK(r); if (!r) return -1; int id = r->id; Edit e; e.length = 8; e.width = 5; edit(p, id, e); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f); if (f) { CHECK_NEAR(f->length, 8, 1e-4); CHECK_NEAR(f->width, 5, 1e-4); } CHECK_NEAR(volume(p.mesh) - V0, -200, vt); q = p; }, true);
    runEdit("Tasche wieder entfernen", q, [&](Part& p) { auto* r = rect(p); CHECK(r); if (!r) return -1; int id = r->id; removeFeature(p, id); return id; }, [&](const Part& p, int) { CHECK(!rect(p)); CHECK_NEAR(volume(p.mesh) - V0, 0, vt); }, true);
    runEdit("Neue Bohrung 5 -> 6,5", P, [&](Part& p) { addBore(p, Vec3d(5, 3, 10), Vec3d(0, 0, 1), 5, 0); int id = must(nearest(p, Type::Bore, Vec3d(5, 3, 0)))->id; edit(p, id, ed(&Edit::diameter, 6.5)); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->radius == 3.25); CHECK(wallError(p, id).maxErr < 1e-5); CHECK_NEAR(volume(p.mesh) - V0, -M_PI * 3.25 * 3.25 * 10, vt); }, true);
    runEdit("Nur Bohrung korrigieren", P, [&](Part& p) { int id = must(nearest(p, Type::Bore, Vec3d(-2, 10, 0)))->id; CorrectOptions o; o.only = {id}; correct(p, o); return id; }, [&](const Part& p, int id) { auto* f = p.find(id); CHECK(f && f->exact); CHECK(wallError(p, id).maxErr < 1e-5); }, true);
  }
}
TEST(arbitrary_pose) {      // Scans liegen beliebig im Raum
  int N = getenv("CADSWEEP") ? atoi(getenv("CADSWEEP")) : 2;      // CADSWEEP=n: weitere Lagen, Rauschpegel und Auflösungen
  for (int c = getenv("CADC") ? atoi(getenv("CADC")) : 0; c < N; c++) {
    bool open = c % 2 == 0; Mesh m = plateScan(c < 2 ? 0.45 : 0.3 + 0.05 * (c % 5), c < 2 ? 0.05 : 0.02 + 0.015 * (c % 4), open, 90 + c); Eigen::Matrix3d R = (Eigen::AngleAxisd(0.7 + c, Vec3d(0.3, -0.8, 0.5).normalized())).toRotationMatrix(); Vec3d T(140, -75, 60); for (auto& v : m.V) v = (R * v.cast<double>() + T).cast<float>();
    Part p = analyze(m); if (verbose()) dump(p); int cnt[12] = {}; for (auto& f : p.features) cnt[(int)f.type]++; CHECK(cnt[(int)Type::Fillet] == 4); CHECK(cnt[(int)Type::Sphere] == 1); CHECK(cnt[(int)Type::Cone] == 1); CHECK(cnt[(int)Type::Slot] >= 1);
    const Feature* b = nullptr; for (auto& f : p.features) if (f.type == Type::Bore && std::fabs(f.radius - 3.95) < 0.03) b = &f; CHECK(b); if (!b) continue; int id = b->id; CHECK_NEAR(std::fabs(b->axis.dot(R.col(2))), 1, 1e-4);
    edit(p, id, ed(&Edit::diameter, 8)); checkMesh(p, !open); double w = wallError(p, id).maxErr; CHECK(w < 2e-5); correct(p, {}); checkMesh(p, !open); int ex = 0, n = 0; for (auto& f : p.features) if (f.type < Type::Circle && f.area > 0) { n++; ex += f.exact; } CHECK(ex == n); CHECK(p.find(id)->radius == 4);
    StepReport r = exportStep(outDir() + "/cad_test_lage" + std::to_string(c) + ".step", p, "Lage"); CHECK(r.facets == 0); CHECK(r.solid == !open); printf("  %d %s: Wandfehler %.1e, exakt %d/%d, STEP E%d Z%d K%d S%d F%d %s\n", c, open ? "offen" : "geschlossen", w, ex, n, r.planes, r.cylinders, r.cones, r.spheres, r.facets, r.note.c_str());
  }
}
/// Quader mit Durchgangsbohrung: A x Z Rechtecke auf der Wand (frei wählbares Seitenverhältnis), unrund, Rauschen gleichverteilt oder normal
static Mesh blockBore(double d, double depth, double noise, bool gauss, double oval, int A, int Z, int R, int seed) {
  Mesh m; std::mt19937 g(seed); std::normal_distribution<double> nd(0, noise); std::uniform_real_distribution<double> ud(-noise, noise); double X = std::max(10.0, 1.6 * d) , Y = std::max(8.0, 1.25 * d), H = depth / 2, r = d / 2;
  A = (A + 3) / 4 * 4; std::map<std::array<int64_t, 3>, int> w;
  auto P = [&](int i, int k, double z) { double a = 2 * M_PI * (i % A) / A, c = std::cos(a), s = std::sin(a), ro = r * (1 + oval * std::cos(2 * a)), t = std::min(X / std::max(1e-9, std::fabs(c)), Y / std::max(1e-9, std::fabs(s))), q = ro + (t - ro) * k / R; Vec3d v(q * c, q * s, z);
    std::array<int64_t, 3> key{llround(v.x() * 1e5), llround(v.y() * 1e5), llround(v.z() * 1e5)}; auto it = w.emplace(key, (int)m.V.size()); if (it.second) m.V.push_back(v.cast<float>()); return it.first->second; };
  auto quad = [&](int a, int b, int c, int e) { m.F.push_back({a, b, c}); m.F.push_back({a, c, e}); };
  for (int i = 0; i < A; i++) {
    for (int k = 0; k < R; k++) for (int s = 0; s < 2; s++) { double z = s ? H : -H; int a = P(i, k, z), b = P(i, k + 1, z), c = P(i + 1, k + 1, z), e = P(i + 1, k, z); if (s) quad(a, b, c, e); else quad(e, c, b, a); }
    for (int j = 0; j < Z; j++) { double z0 = -H + depth * j / Z, z1 = -H + depth * (j + 1) / Z; quad(P(i, R, z0), P(i + 1, R, z0), P(i + 1, R, z1), P(i, R, z1)); quad(P(i + 1, 0, z0), P(i, 0, z0), P(i, 0, z1), P(i + 1, 0, z1)); } }
  for (auto& v : m.V) for (int k = 0; k < 3; k++) v[k] += (float)(gauss ? nd(g) : ud(g));
  return m; }
TEST(bore_sweep) {
  struct C { double d, depth, noise; bool gauss; double oval; int A, Z, R; }; std::vector<C> cs{{7.72, 20, 0.03, false, 0.012, 96, 16, 14}};
  for (double d : {3.0, 5.0, 8.0, 14.0, 30.0}) for (double rel : {0.34, 0.8, 2.0}) for (double n : {0.02, 0.05, 0.08}) for (int el = 0; el < 2; el++) {
    double L = d * rel, e = el ? std::clamp(d / 30, 0.2, 0.6) : std::clamp(d / 18, 0.3, 0.7); if (L > 30) continue;
    cs.push_back({d, L, n, true, 0.004, std::max(24, (int)std::lround(M_PI * d / e)), std::max(3, (int)std::lround(L / (el ? 4 * e : e))), (int)std::clamp(12.0 / (el ? 2.5 * e : 1.5 * e), 6.0, 30.0)}); }
  int bad = 0, i = 0; for (auto& c : cs) {
    int k = i++; if (getenv("CADC") && atoi(getenv("CADC")) != k) continue; const int sd = getenv("CADSEED") ? atoi(getenv("CADSEED")) : 0; Mesh m = blockBore(c.d, c.depth, c.noise, c.gauss, c.oval, c.A, c.Z, c.R, 17 + k + 1000 * sd); std::string why; Vec3d ax = Vec3d::UnitZ();
    if (sd) { Eigen::Matrix3d Q = Eigen::AngleAxisd(0.37 * sd + 0.11 * k, Vec3d(0.4, 0.7 - 0.1 * sd, -0.5).normalized()).toRotationMatrix(); ax = Q.col(2); for (auto& v : m.V) v = (Q * v.cast<double>() + Vec3d(50, -30, 20)).cast<float>(); }      // CADSEED=n: anderes Rauschen und gedrehte Lage
    Part p;
    try { p = analyze(m); const Feature* b = nullptr; for (auto& f : p.features) if (f.type == Type::Bore && (!b || f.area > b->area)) b = &f;
      if (verbose()) dump(p);
      if (!b) why = "keine Bohrung"; else { int id = b->id; double soll = std::ceil(c.d * 2 + 0.4) / 2, ra = b->axis.cross(ax).norm(); char t[160]; snprintf(t, sizeof t, "r %.3f Achse %.2f Grad Konf %.2f", b->radius, ra * 57.3, b->confidence); if (std::fabs(2 * b->radius - c.d) > std::max(0.05, 1.2 * c.noise) || b->coverage < 330) why = std::string("ungenau: ") + t;
        Part q = p; edit(q, id, ed(&Edit::diameter, soll)); const Feature* f = q.find(id); double e = wallError(q, id).maxErr; if (!f || f->radius != soll / 2 || e > 1e-4) why = "Änderung ungenau"; if (!manifold(q.mesh, true)) why = "Netz offen"; int nb = 0; for (auto& x : q.features) nb += x.type == Type::Bore; if (nb != 1) why += " mehrere Bohrungen"; } } catch (const std::exception& e) { why = e.what(); }
    if (!why.empty()) { bad++; printf("  Fall %d: d %.2f Tiefe %.1f Rauschen %.2f A %d Z %d R %d (%zu Dreiecke): %s\n", k, c.d, c.depth, c.noise, c.A, c.Z, c.R, m.F.size(), why.c_str()); } }
  printf("  %d von %zu Fällen in Ordnung\n", i - bad, cs.size()); CHECK(bad == 0);
}
TEST(large_mesh_timing) {        // nur auf Wunsch (CADBIG=Kantenlänge), Erzeugung des Netzes dauert länger
  const char* b = getenv("CADBIG"); if (!b) return; Part p; Mesh m = plateScan(atof(b), 0.03, true, 7); auto t0 = std::chrono::steady_clock::now(); std::clock_t c0 = std::clock(); float lastP = -1;
  p = analyze(m, {}, [&](float f, const char* w) { if (verbose() && f > lastP + 0.03f) { lastP = f; printf("   %4.0f%% %-24s %.2f s, CPU %.2f s\n", f * 100, w, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), double(std::clock() - c0) / CLOCKS_PER_SEC); } return true; });
  double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); const Feature* f = nearest(p, Type::Bore, Vec3d(-18, 6, 0)); CHECK(f); if (!f) return; int id = f->id; CHECK_NEAR(f->radius, 3.95, 0.02); if (verbose()) dump(p);
  t0 = std::chrono::steady_clock::now(); edit(p, id, ed(&Edit::diameter, 8)); double e = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); checkMesh(p, false); CHECK(wallError(p, id).maxErr < 1e-5);
  Part q = p; t0 = std::chrono::steady_clock::now(); correct(q, {}); double c = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); checkMesh(q, false);
  printf("  %zu Dreiecke, %zu Merkmale: Analyse %.2f s, Bohrung 8 mm %.2f s, Korrektur %.2f s\n", m.F.size(), p.features.size(), s, e, c);
}
TEST_MAIN()
