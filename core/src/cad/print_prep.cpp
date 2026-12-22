// Druckvorbereitung: Prüfung, Aufstellrichtung, ebene Auflage, Aushöhlen. Z = Aufbaurichtung.
#include <manifold/manifold.h>

#include <algorithm>
#include <cmath>
#include <numeric>

#include "base/log.h"
#include "base/parallel.h"
#include "cad/tools.h"
#include "geom/mesh_ops.h"

namespace scany {
namespace {
constexpr float kPi = 3.14159265358979f;

Vec3f rawNormal(const Mesh& m, size_t f) {
  const Vec3i& t = m.F[f];
  return (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]);
}

void flipFaces(Mesh& m) {
  const bool uv = m.UV.size() == 3 * m.F.size();
  for (size_t i = 0; i < m.F.size(); i++) {
    std::swap(m.F[i][1], m.F[i][2]);
    if (uv) std::swap(m.UV[3 * i + 1], m.UV[3 * i + 2]);
  }
  for (auto& n : m.N) n = -n;
}

// Deutsche Zahl mit Komma
std::string num(double v, int digits) {
  char b[48];
  snprintf(b, sizeof b, "%.*f", digits, v);
  std::string s = b;
  std::replace(s.begin(), s.end(), '.', ',');
  return s;
}

// Fläche eines Schnitts aus den Konturen (Innenkonturen laufen gegenläufig und werden abgezogen)
double contourArea(const std::vector<std::vector<Vec3f>>& c) {
  double a = 0;
  for (auto& l : c)
    for (size_t i = 0; i + 1 < l.size(); i++) a += 0.5 * ((double)l[i].x() * l[i + 1].y() - (double)l[i + 1].x() * l[i].y());
  return std::fabs(a);
}
double contactArea(const Mesh& m, float zmin, float eps) {
  double a = 0;
  for (size_t i = 0; i < m.F.size(); i++) {
    const Vec3i& f = m.F[i];
    if (std::max({m.V[f[0]].z(), m.V[f[1]].z(), m.V[f[2]].z()}) > zmin + eps) continue;
    const Vec3f n = rawNormal(m, i);
    if (n.z() < 0) a += -0.5 * n.z();
  }
  return a;
}

// 2D-Hülle, Test auf Innenliegen des Schwerpunkts mit Reserve
bool insideHull(std::vector<Eigen::Vector2f>& p, const Eigen::Vector2f& c, float margin) {
  if (p.size() < 3) return false;
  std::sort(p.begin(), p.end(), [](auto& a, auto& b) { return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y()); });
  std::vector<Eigen::Vector2f> h(2 * p.size() + 1);
  size_t k = 0;
  auto cr = [](const Eigen::Vector2f& o, const Eigen::Vector2f& a, const Eigen::Vector2f& b) {
    return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
  };
  for (size_t i = 0; i < p.size(); i++) { while (k >= 2 && cr(h[k - 2], h[k - 1], p[i]) <= 0) k--; h[k++] = p[i]; }
  for (size_t i = p.size() - 1, t = k + 1; i-- > 0;) { while (k >= t && cr(h[k - 2], h[k - 1], p[i]) <= 0) k--; h[k++] = p[i]; }
  if (k < 4) return false;
  for (size_t i = 0; i + 1 < k; i++) {
    const float l = (h[i + 1] - h[i]).norm();
    if (l > 0 && cr(h[i], h[i + 1], c) < margin * l) return false;
  }
  return true;
}
}  // namespace

PrintCheck checkPrint(const Mesh& m, float overhangDeg, float minWall, float densityGcm3, const Progress& p) {
  if (m.empty()) throw Error("Druckprüfung: Das Netz ist leer.");
  PrintCheck r;
  report(p, 0, "Netz wird geprüft");
  const MeshStats st = meshStats(m);
  r.closed = st.closed;
  r.holes = (int)st.boundaryLoops;
  r.nonManifold = (int)st.nonManifoldEdges;
  r.components = (int)st.components;
  r.volume = std::fabs(st.volume);
  r.area = st.area;
  r.size = st.box.size();
  r.weightGrams = r.volume / 1000.0 * std::max(0.f, densityGcm3);
  report(p, 0.2f, "Überhänge werden geprüft");
  const float zmin = st.box.lo.z(), eps = std::max(0.02f, 2e-4f * st.box.diag());
  const float lim = -std::sin(std::clamp(overhangDeg, 0.f, 89.9f) * kPi / 180);
  const bool inverted = st.closed && st.volume < 0;
  const float sgn = inverted ? -1.f : 1.f;
  std::vector<double> cum(m.F.size() + 1, 0);
  for (size_t i = 0; i < m.F.size(); i++) {
    const Vec3f n = sgn * rawNormal(m, i);
    const float l = n.norm();
    cum[i + 1] = cum[i] + (std::isfinite(l) ? 0.5 * l : 0.0);
    if (!(l > 0)) continue;
    const Vec3i& f = m.F[i];
    const float top = std::max({m.V[f[0]].z(), m.V[f[1]].z(), m.V[f[2]].z()});
    if (n.z() < 0 && top <= zmin + eps) r.contactArea += -0.5 * n.z();
    else if (n.z() < lim * l) r.overhangArea += 0.5 * l;
  }
  // Wandstärke: Strahlen von flächengleich verteilten Punkten nach innen
  report(p, 0.35f, "Wandstärke wird gemessen");
  if (cum.back() > 0) {
    const MeshIndex idx(m);
    const size_t N = 20000;
    std::vector<float> t(N, -1.f);
    const float e = std::max(1e-4f, 1e-5f * st.box.diag());
    for (int part = 0; part < 4; part++) {
      report(p, 0.45f + 0.13f * part, "Wandstärke wird gemessen");
      parallelFor(N / 4, 64, [&](size_t q) {
        const size_t i = q * 4 + part;
        const double x = (i + 0.5) / N * cum.back();
        const size_t f = std::min<size_t>(m.F.size() - 1, std::upper_bound(cum.begin(), cum.end(), x) - cum.begin() - 1);
        // deterministische, gut verteilte Lage im Dreieck
        float a = std::fmod(0.754877666f * (i + 1), 1.f), b = std::fmod(0.569840291f * (i + 1), 1.f);
        if (a + b > 1) { a = 1 - a; b = 1 - b; }
        const Vec3i& F = m.F[f];
        const Vec3f o = (1 - a - b) * m.V[F[0]] + a * m.V[F[1]] + b * m.V[F[2]];
        const Vec3f n = (sgn * rawNormal(m, f)).normalized();
        if (!n.allFinite()) return;
        // nur echter Austritt aus dem Material zählt; streifende Treffer (Rauschen, Falten) werden übersprungen
        float s0 = e;
        for (int hop = 0; hop < 4; hop++) {
          const RayHit h = idx.raycast(o - s0 * n, -n);
          if (h.face < 0) return;
          const Vec3f hn = sgn * rawNormal(m, h.face);
          if (h.face != (int)f && hn.dot(-n) > 0.3f * hn.norm()) { t[i] = h.t + s0; return; }
          s0 += h.t + e;
        }
      });
    }
    std::vector<float> v;
    size_t thin = 0;
    for (float x : t) if (x >= 0) { v.push_back(x); thin += x < minWall; }
    if (!v.empty()) {
      const size_t k = v.size() / 100;
      std::nth_element(v.begin(), v.begin() + k, v.end());
      r.minThickness = v[k];
      r.thinFraction = (double)thin / v.size();
    }
  }
  // ---- Hinweise ----
  auto& H = r.hints;
  if (!r.closed) {
    if (r.holes == 1) H.push_back("Das Netz hat 1 Loch und ist nicht wasserdicht.");
    else if (r.holes > 1) H.push_back("Das Netz hat " + std::to_string(r.holes) + " Löcher und ist nicht wasserdicht.");
    else H.push_back("Das Netz ist nicht wasserdicht.");
  }
  if (r.nonManifold > 0)
    H.push_back((r.nonManifold == 1 ? std::string("1 Kante ist") : std::to_string(r.nonManifold) + " Kanten sind") + " fehlerhaft verbunden. Bitte das Netz reparieren.");
  if (inverted) H.push_back("Innen und außen sind vertauscht. Bitte das Netz reparieren.");
  if (r.components > 1) H.push_back("Das Modell besteht aus " + std::to_string(r.components) + " getrennten Teilen.");
  if (r.thinFraction > 0.01)
    H.push_back("Etwa " + num(std::max(1.0, 100 * r.thinFraction), 0) + " % der Oberfläche sind dünner als " + num(minWall, 1) + " mm (dünnste Stellen ca. " + num(r.minThickness, 1) + " mm).");
  if (r.overhangArea > 0.02 * r.area)
    H.push_back("Überhänge auf " + num(r.overhangArea / 100, 1) + " cm² – Stützmaterial oder eine andere Ausrichtung wird empfohlen.");
  if (r.contactArea < 0.01 * r.area || r.contactArea < 20)
    H.push_back("Die Auflagefläche ist sehr klein (" + num(r.contactArea, 0) + " mm²). Eine ebene Grundfläche oder ein Rand (Brim) verbessert die Haftung.");
  if (r.size.maxCoeff() < 5) H.push_back("Das Modell ist sehr klein (" + num(r.size.maxCoeff(), 1) + " mm). Bitte den Maßstab prüfen.");
  if (r.size.maxCoeff() > 250) H.push_back("Das Modell ist " + num(r.size.maxCoeff(), 0) + " mm groß und passt auf viele Drucker nicht am Stück.");
  if (H.empty()) H.push_back("Das Modell ist druckbereit.");
  report(p, 1, "Fertig");
  return r;
}

// ---------------------------------------------------------------------------------------------
std::vector<Orientation> suggestOrientations(const Mesh& m, float overhangDeg, int maxCount) {
  std::vector<Orientation> out;
  if (m.empty() || maxCount < 1) return out;
  const size_t nf = m.F.size();
  std::vector<Vec3f> n(nf);
  std::vector<float> ar(nf);
  double total = 0;
  Vec3d ctr = Vec3d::Zero();
  double vol = 0;
  for (size_t i = 0; i < nf; i++) {
    const Vec3f q = rawNormal(m, i);
    const float l = q.norm();
    ar[i] = std::isfinite(l) ? 0.5f * l : 0;
    n[i] = l > 0 ? Vec3f(q / l) : Vec3f(Vec3f::Zero());
    total += ar[i];
    const Vec3d a = m.V[m.F[i][0]].cast<double>(), b = m.V[m.F[i][1]].cast<double>(), c = m.V[m.F[i][2]].cast<double>();
    const double v = a.dot(b.cross(c)) / 6;
    vol += v;
    ctr += v * (a + b + c) / 4;
  }
  if (!(total > 0)) return out;
  const BBox box = bboxOf(m.V);
  // Schwerpunkt des Volumens (bei offenen Netzen Mitte)
  Vec3f com = std::fabs(vol) > 1e-9 ? Vec3f((ctr / vol).cast<float>()) : box.center();
  if (!com.allFinite() || (com - box.center()).norm() > box.diag()) com = box.center();

  // Kandidaten für "unten": häufige Flächennormalen, Hüllflächen (stabile Lagen), Achsen
  std::vector<std::pair<double, Vec3f>> cand;
  auto addClusters = [&](const std::vector<Vec3f>& nn, const std::vector<float>& a, size_t top, double bonus) {
    constexpr int G = 12;
    std::vector<Vec3d> s(6 * G * G, Vec3d::Zero());
    for (size_t i = 0; i < nn.size(); i++) {
      int ax;
      const float mx = nn[i].cwiseAbs().maxCoeff(&ax);
      if (!(mx > 0)) continue;
      const float x = nn[i][(ax + 1) % 3] / mx, y = nn[i][(ax + 2) % 3] / mx;
      // Raster leicht versetzt, damit Achsrichtungen nicht auf Zellgrenzen fallen
      const int ix = std::clamp((int)((x + 1.077f) / 2.154f * G), 0, G - 1), iy = std::clamp((int)((y + 1.077f) / 2.154f * G), 0, G - 1);
      s[(ax * 2 + (nn[i][ax] < 0)) * G * G + ix * G + iy] += (double)a[i] * nn[i].cast<double>();
    }
    std::vector<std::pair<double, Vec3f>> c;
    for (auto& v : s) if (v.norm() > 0) c.push_back({v.norm() * bonus, Vec3f(v.normalized().cast<float>())});
    std::sort(c.begin(), c.end(), [](auto& x, auto& y) { return x.first > y.first; });
    if (c.size() > top) c.resize(top);
    // Richtung innerhalb der Häufung schärfen (nur nahe Normalen mitteln)
    for (auto& k : c) {
      Vec3d r = Vec3d::Zero();
      for (size_t i = 0; i < nn.size(); i++) if (nn[i].dot(k.second) > 0.985f) r += (double)a[i] * nn[i].cast<double>();
      if (r.norm() > 0) k.second = r.normalized().cast<float>();
      cand.push_back(k);
    }
  };
  addClusters(n, ar, 24, 1.0);
  {
    std::vector<manifold::vec3> pts;
    const size_t st = std::max<size_t>(1, m.V.size() / 200000);
    for (size_t i = 0; i < m.V.size(); i += st) if (m.V[i].allFinite()) pts.push_back({m.V[i].x(), m.V[i].y(), m.V[i].z()});
    const manifold::MeshGL64 h = manifold::Manifold::Hull(pts).GetMeshGL64();
    std::vector<Vec3f> hn;
    std::vector<float> ha;
    for (size_t t = 0; t + 2 < h.triVerts.size(); t += 3) {
      Vec3d q[3];
      for (int k = 0; k < 3; k++) { const double* v = &h.vertProperties[h.triVerts[t + k] * h.numProp]; q[k] = Vec3d(v[0], v[1], v[2]); }
      const Vec3d c = (q[1] - q[0]).cross(q[2] - q[0]);
      if (!(c.norm() > 0)) continue;
      hn.push_back(c.normalized().cast<float>());
      ha.push_back((float)(0.5 * c.norm()));
    }
    addClusters(hn, ha, 24, 1.0);
  }
  for (int k = 0; k < 3; k++) for (float s : {-1.f, 1.f}) { Vec3f d = Vec3f::Zero(); d[k] = s; cand.push_back({k == 2 && s < 0 ? 1e30 : 0.0, d}); }
  std::stable_sort(cand.begin(), cand.end(), [](auto& x, auto& y) { return x.first > y.first; });
  std::vector<Vec3f> dirs;
  for (auto& c : cand) {
    bool dup = false;
    for (auto& d : dirs) if (d.dot(c.second) > 0.9995f) dup = true;
    if (!dup) dirs.push_back(c.second);
  }
  const float sn = -std::sin(std::clamp(overhangDeg, 0.f, 89.9f) * kPi / 180);
  const float eps = std::max(0.05f, 0.002f * box.diag());
  std::vector<Orientation> res(dirs.size());
  parallelFor(dirs.size(), 1, [&](size_t k) {
    const Vec3f u = -dirs[k];
    std::vector<float> h(m.V.size());
    float lo = 1e30f, hi = -1e30f;
    for (size_t i = 0; i < m.V.size(); i++) { h[i] = u.dot(m.V[i]); lo = std::min(lo, h[i]); hi = std::max(hi, h[i]); }
    double over = 0, cont = 0;
    for (size_t i = 0; i < nf; i++) {
      const float c = n[i].dot(u);
      if (c > -0.3f && c > sn) continue;
      const Vec3i& f = m.F[i];
      if (c < -0.9f && std::max({h[f[0]], h[f[1]], h[f[2]]}) <= lo + eps) cont += -c * ar[i];
      else if (c < sn) over += ar[i];
    }
    // Standfestigkeit: Schwerpunkt über der Auflage?
    const Vec3f ex = u.unitOrthogonal(), ey = u.cross(ex);
    std::vector<Eigen::Vector2f> foot;
    for (size_t i = 0; i < m.V.size(); i++) if (h[i] <= lo + eps) foot.push_back({ex.dot(m.V[i]), ey.dot(m.V[i])});
    const bool stable = insideHull(foot, {ex.dot(com), ey.dot(com)}, 0.01f * box.diag());
    Orientation& o = res[k];
    o.R = Eigen::Quaternionf::FromTwoVectors(u, Vec3f::UnitZ()).toRotationMatrix();
    if (u.dot(Vec3f::UnitZ()) > 0.99999f) o.R.setIdentity();
    o.overhangArea = (float)over;
    o.contactArea = (float)cont;
    o.height = hi - lo;
    // Güte 0..100: wenig Überhang, viel Auflage, geringe Höhe, standfest
    o.score = (float)(60 * (1 - std::min(1.0, over / (0.25 * total))) + 25 * std::min(1.0, cont / (0.15 * total)) + 15 * (1 - (hi - lo) / std::max(1e-6f, box.diag())) - (stable ? 0 : 30));
  });
  std::stable_sort(res.begin(), res.end(), [](const Orientation& a, const Orientation& b) { return a.score > b.score + 1e-3f; });
  if ((int)res.size() > maxCount) res.resize(maxCount);
  return res;
}

Eigen::Affine3f preparePrint(Mesh& m, const PrintPrepOptions& o, const Progress& p) {
  if (m.empty()) throw Error("Druckvorbereitung: Das Netz ist leer.");
  Eigen::Affine3f T = Eigen::Affine3f::Identity();
  auto sub = [&](float a, float b, const char*) { return Progress([&p, a, b](float f, const char* s) { return !p || p(a + (b - a) * f, s); }); };
  if (o.repair) {
    report(p, 0, "Netz wird repariert");
    repairMesh(m, sub(0, 0.25f, ""));
    if (m.empty()) throw Error("Druckvorbereitung: Nach der Reparatur ist nichts übrig geblieben.");
  }
  if (o.closeHoles) {
    report(p, 0.25f, "Löcher werden geschlossen");
    fillHoles(m, 0, HoleFill::Flat, sub(0.25f, 0.5f, ""));
  }
  if (o.repair) {
    const MeshStats s = meshStats(m);
    if (s.closed && s.volume < 0) flipFaces(m);
  }
  if (o.autoOrient) {
    report(p, 0.5f, "Beste Aufstellrichtung wird gesucht");
    const auto best = suggestOrientations(m, o.overhangDeg, 1);
    if (!best.empty() && !best[0].R.isIdentity(1e-6f)) {
      T.linear() = best[0].R;
      transform(m, T);
    }
  }
  if (o.flatBase && o.flatBaseCut > 0) {
    report(p, 0.8f, "Ebene Grundfläche wird erzeugt");
    const BBox b = bboxOf(m.V);
    const float cut = std::min(o.flatBaseCut, 0.2f * b.size().z()), z = b.lo.z() + cut;
    // Nur schneiden, wenn die Unterseite nicht schon eben ist
    const double have = contactArea(m, b.lo.z(), std::max(1e-3f, 1e-5f * b.diag()));
    const double want = contourArea(sectionContours(m, Vec3f::UnitZ(), -z));
    if (cut > 0 && want > 0 && have < 0.9 * want) {
      Mesh keep = m;
      cutPlane(m, Vec3f::UnitZ(), -z, true);
      if (m.empty()) m = std::move(keep);
    }
  }
  if (o.dropToBed) {
    const BBox b = bboxOf(m.V);
    Eigen::Affine3f D = Eigen::Affine3f::Identity();
    D.translation() = Vec3f(-b.center().x(), -b.center().y(), -b.lo.z());
    transform(m, D);
    T = D * T;
  }
  report(p, 1, "Fertig");
  return T;
}

// ---------------------------------------------------------------------------------------------
namespace {
// Innen/Außen-Raster über Strahlen in z-Richtung (Umlaufzahl)
struct InsideGrid {
  Vec3f lo;
  float h = 1;
  int nx = 0, ny = 0, nz = 0;
  std::vector<uint64_t> bits;
  bool at(const Vec3f& q) const {
    const int x = (int)std::lround((q.x() - lo.x()) / h), y = (int)std::lround((q.y() - lo.y()) / h), z = (int)std::lround((q.z() - lo.z()) / h);
    if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) return false;
    const size_t i = ((size_t)y * nx + x) * nz + z;
    return bits[i >> 6] >> (i & 63) & 1;
  }
  InsideGrid(const Mesh& m, const BBox& b, float h_) : h(h_) {
    lo = b.lo - Vec3f(0.5137f, 0.4871f, 0.5f) * h;  // versetzt -> Strahlen treffen kaum Kanten/Ecken genau
    const Vec3f s = b.hi - lo;
    nx = (int)(s.x() / h) + 2; ny = (int)(s.y() / h) + 2; nz = (int)(s.z() / h) + 2;
    struct X { float z; int8_t w; };
    std::vector<uint32_t> cnt((size_t)nx * ny + 1, 0);
    std::vector<X> xs;
    auto scan = [&](auto&& fn) {
      for (size_t i = 0; i < m.F.size(); i++) {
        const Vec3f &a = m.V[m.F[i][0]], &c = m.V[m.F[i][1]], &d = m.V[m.F[i][2]];
        const double det = (double)(c.x() - a.x()) * (d.y() - a.y()) - (double)(d.x() - a.x()) * (c.y() - a.y());
        if (det == 0) continue;
        const int x0 = std::max(0, (int)std::ceil((std::min({a.x(), c.x(), d.x()}) - lo.x()) / h)), x1 = std::min(nx - 1, (int)std::floor((std::max({a.x(), c.x(), d.x()}) - lo.x()) / h));
        const int y0 = std::max(0, (int)std::ceil((std::min({a.y(), c.y(), d.y()}) - lo.y()) / h)), y1 = std::min(ny - 1, (int)std::floor((std::max({a.y(), c.y(), d.y()}) - lo.y()) / h));
        for (int y = y0; y <= y1; y++)
          for (int x = x0; x <= x1; x++) {
            const double px = lo.x() + (double)x * h, py = lo.y() + (double)y * h;
            // Kantenfunktion in fester Reihenfolge -> benachbarte Dreiecke entscheiden identisch
            auto side = [&](const Vec3f& p, const Vec3f& q) {
              const bool sw = p.x() > q.x() || (p.x() == q.x() && p.y() > q.y());
              const Vec3f &u = sw ? q : p, &v = sw ? p : q;
              const double e = ((double)v.x() - u.x()) * (py - u.y()) - ((double)v.y() - u.y()) * (px - u.x());
              const bool left = e >= 0;
              return sw ? !left : left;
            };
            const bool s0 = side(a, c), s1 = side(c, d), s2 = side(d, a);
            if (s0 != s1 || s1 != s2 || s0 != (det > 0)) continue;
            const double l1 = ((px - a.x()) * (d.y() - a.y()) - (d.x() - a.x()) * (py - a.y())) / det;
            const double l2 = ((c.x() - a.x()) * (py - a.y()) - (px - a.x()) * (c.y() - a.y())) / det;
            fn((size_t)y * nx + x, X{(float)(a.z() + l1 * (c.z() - a.z()) + l2 * (d.z() - a.z())), (int8_t)(det > 0 ? -1 : 1)});
          }
      }
    };
    scan([&](size_t c, const X&) { cnt[c + 1]++; });
    for (size_t i = 0; i + 1 < cnt.size(); i++) cnt[i + 1] += cnt[i];
    xs.resize(cnt.back());
    {
      std::vector<uint32_t> pos(cnt.begin(), cnt.end() - 1);
      scan([&](size_t c, const X& x) { xs[pos[c]++] = x; });
    }
    bits.assign(((size_t)nx * ny * nz + 63) / 64, 0);
    for (size_t c = 0; c < (size_t)nx * ny; c++) {
      std::sort(xs.begin() + cnt[c], xs.begin() + cnt[c + 1], [](const X& a, const X& b) { return a.z < b.z; });
      int w = 0;
      uint32_t q = cnt[c];
      for (int z = 0; z < nz; z++) {
        const float zz = lo.z() + z * h;
        while (q < cnt[c + 1] && xs[q].z <= zz) w += xs[q++].w;
        if (w > 0) { const size_t i = c * nz + z; bits[i >> 6] |= 1ull << (i & 63); }
      }
    }
  }
};

Mesh fromManifold(const manifold::Manifold& M) {
  const manifold::MeshGL64 g = M.GetMeshGL64();
  Mesh r;
  r.V.resize(g.NumVert());
  for (size_t i = 0; i < r.V.size(); i++) {
    const double* v = &g.vertProperties[i * g.numProp];
    r.V[i] = Vec3f((float)v[0], (float)v[1], (float)v[2]);
  }
  for (size_t t = 0; t + 2 < g.triVerts.size(); t += 3) r.F.push_back(Vec3i((int)g.triVerts[t], (int)g.triVerts[t + 1], (int)g.triVerts[t + 2]));
  return r;
}
}  // namespace

void hollow(Mesh& m, float wall, float drain, const Progress& p) {
  if (m.empty()) throw Error("Aushöhlen: Das Netz ist leer.");
  if (!(wall > 0)) throw Error("Aushöhlen: Bitte eine Wandstärke größer als 0 angeben.");
  report(p, 0, "Netz wird geprüft");
  Mesh src = m;
  MeshStats st = meshStats(src);
  if (!st.closed) {
    repairMesh(src);
    st = meshStats(src);
  }
  if (!st.closed) {
    if (st.boundaryLoops > 0) throw Error("Aushöhlen: Das Netz hat noch " + std::to_string(st.boundaryLoops) + (st.boundaryLoops == 1 ? " Loch" : " Löcher") + ". Bitte zuerst alle Löcher schließen.");
    throw Error("Aushöhlen: Das Netz ist nicht wasserdicht. Bitte zuerst reparieren.");
  }
  if (st.volume < 0) flipFaces(src);
  const BBox box = bboxOf(src.V);
  BBox in;
  in.lo = box.lo + Vec3f::Constant(0.98f * wall);
  in.hi = box.hi - Vec3f::Constant(0.98f * wall);
  const char* tooThick = "Aushöhlen: Die Wandstärke ist für dieses Objekt zu groß – es bleibt kein Hohlraum.";
  if ((in.hi - in.lo).minCoeff() <= 0) throw Error(tooThick);

  // Rasterweite: fein genug für die Wandstärke, aber Speicher begrenzen (Level-Set-Feld von Manifold)
  float h = 0.5f * wall;
  const double boxVol = (double)(in.hi - in.lo).x() * (in.hi - in.lo).y() * (in.hi - in.lo).z();
  h = std::clamp((float)std::cbrt(boxVol / 2.5e6), h, 0.9f * wall);
  auto mem = [&](float e) {
    const Vec3f n = (in.hi - in.lo) / e + Vec3f::Constant(3);  // y und z werden intern auf Zweierpotenzen aufgerundet
    return 16.0 * n.x() * std::exp2(std::floor(std::log2(n.y())) + 1) * std::exp2(std::floor(std::log2(n.z())) + 1);
  };
  while (mem(h) > 300e6) h *= 1.05f;
  if (h > 1.1f * wall) throw Error("Aushöhlen: Das Objekt ist für diese Wandstärke zu groß. Bitte mindestens " + num(std::ceil(h * 10) / 10, 1) + " mm wählen.");

  report(p, 0.05f, "Innenraum wird berechnet");
  const InsideGrid grid(src, box, h);
  const MeshIndex idx(src);
  const float far = wall + 2.5f * h;
  // Grobe Blöcke: Bereiche weit weg von der gesuchten Fläche (Tiefe = wall) brauchen keine genaue Abstandssuche
  const float bs = 3 * h, br = 0.8661f * bs, band = 2 * h;
  const Vec3f blo = in.lo - Vec3f::Constant(0.5f * h);
  const Vec3i bn = ((in.hi - blo) / bs).cast<int>() + Vec3i(2, 2, 2);
  std::vector<float> bd((size_t)bn.x() * bn.y() * bn.z());
  parallelFor(bd.size(), 256, [&](size_t i) {
    const int x = (int)(i % bn.x()), y = (int)(i / bn.x() % bn.y()), z = (int)(i / bn.x() / bn.y());
    const Vec3f c = blo + bs * Vec3f(x + 0.5f, y + 0.5f, z + 0.5f);
    const float lim = wall + band + br;
    const auto q = idx.closest(c, 1.01f * lim);
    bd[i] = q.face >= 0 ? std::min(q.dist, lim) : lim;
  });
  report(p, 0.1f, "Innenraum wird berechnet");
  double est = 0;
  for (int k = 0; k < 3; k++) est = k ? est * ((in.hi - in.lo)[k] / h + 1) : (in.hi - in.lo)[k] / h + 1;
  est *= 2;  // raumzentriertes Gitter
  double evald = 0;
  auto sdf = [&](manifold::VecView<const manifold::vec3> q, manifold::VecView<double> out) {
    evald += (double)q.size();
    report(p, 0.1f + 0.6f * (float)std::min(1.0, evald / est), "Innenraum wird berechnet");
    parallelFor(q.size(), 256, [&](size_t i) {
      const Vec3f x((float)q[i].x, (float)q[i].y, (float)q[i].z);
      if (!grid.at(x)) { out[i] = -(double)wall; return; }
      const Vec3i b = ((x - blo) / bs).cast<int>().cwiseMax(0).cwiseMin(bn - Vec3i(1, 1, 1));
      const float dc = bd[((size_t)b.z() * bn.y() + b.y()) * bn.x() + b.x()];
      if (dc - br >= 0.999f * (wall + band)) { out[i] = band; return; }
      if (dc + br < wall - band) { out[i] = dc + br - wall; return; }
      const auto c = idx.closest(x, far);
      out[i] = (double)std::min(c.face >= 0 ? c.dist : far, far) - wall;
    });
  };
  const manifold::Box mb({in.lo.x(), in.lo.y(), in.lo.z()}, {in.hi.x(), in.hi.y(), in.hi.z()});
  manifold::Manifold cav = manifold::Manifold::LevelSetBatch(sdf, mb, h, 0, -1, false);
  if (cav.Status() != manifold::Manifold::Error::NoError) throw Error("Aushöhlen: Der Hohlraum konnte nicht berechnet werden.");
  cav = cav.Simplify(0.01 * wall);
  report(p, 0.75f, "Hohlraum wird eingesetzt");
  // Winzige Bläschen weglassen
  std::vector<manifold::Manifold> parts;
  for (auto& c : cav.Decompose()) if (c.Volume() > 3.0 * wall * wall * wall) parts.push_back(c);
  if (parts.empty()) throw Error(tooThick);

  // Hohlraum mit umgedrehter Orientierung anhängen -> Außenfläche samt Farben/Textur bleibt unverändert
  const size_t nv0 = src.V.size(), nf0 = src.F.size();
  const bool hc = src.C.size() == nv0, ht = src.tag.size() == nf0, hu = src.UV.size() == 3 * nf0;
  const bool hn = !src.N.empty();
  Mesh r = src;
  r.N.clear();
  std::vector<Mesh> cavM;
  for (auto& c : parts) {
    Mesh x = fromManifold(c);
    const int o = (int)r.V.size();
    r.V.insert(r.V.end(), x.V.begin(), x.V.end());
    for (auto& f : x.F) r.F.push_back(Vec3i(f[0] + o, f[2] + o, f[1] + o));
    cavM.push_back(std::move(x));
  }
  // Attribute der neuen Flächen vom nächstgelegenen Außenpunkt
  auto cornerWeights = [&](int f, const Vec3f& q) {
    const Vec3d a = src.V[src.F[f][0]].cast<double>(), b = src.V[src.F[f][1]].cast<double>(), c = src.V[src.F[f][2]].cast<double>(), x = q.cast<double>();
    const Vec3d n = (b - a).cross(c - a);
    const double d = n.squaredNorm();
    Vec3f w(1, 0, 0);
    if (d > 0) {
      w[1] = (float)((x - a).cross(c - a).dot(n) / d);
      w[2] = (float)((b - a).cross(x - a).dot(n) / d);
      w[1] = std::clamp(w[1], 0.f, 1.f);
      w[2] = std::clamp(w[2], 0.f, 1.f - w[1]);
      w[0] = 1 - w[1] - w[2];
    }
    return w;
  };
  auto colorOf = [&](int f, const Vec3f& w) {
    Rgba c;
    for (int k = 0; k < 4; k++) c[k] = (uint8_t)std::clamp(w[0] * src.C[src.F[f][0]][k] + w[1] * src.C[src.F[f][1]][k] + w[2] * src.C[src.F[f][2]][k] + 0.5f, 0.f, 255.f);
    return c;
  };
  auto uvOf = [&](int f, const Vec3f& w) { return Vec2f(w[0] * src.UV[3 * f] + w[1] * src.UV[3 * f + 1] + w[2] * src.UV[3 * f + 2]); };
  auto fillNew = [&](Mesh& x, const std::vector<int>& srcFace, size_t vFrom) {  // srcFace[f] < 0 -> neue Fläche
    if (hc) {
      x.C.resize(x.V.size());
      parallelFor(x.V.size() - vFrom, 256, [&](size_t i) {
        const auto c = idx.closest(x.V[vFrom + i]);
        x.C[vFrom + i] = c.face >= 0 ? colorOf(c.face, cornerWeights(c.face, c.p)) : Rgba{200, 200, 200, 255};
      });
    }
    if (hu) {
      x.UV.resize(3 * x.F.size());
      parallelFor(x.F.size(), 256, [&](size_t i) {
        if (srcFace[i] >= 0) return;
        const auto c = idx.closest((x.V[x.F[i][0]] + x.V[x.F[i][1]] + x.V[x.F[i][2]]) / 3.f);
        const Vec2f uv = c.face >= 0 ? uvOf(c.face, cornerWeights(c.face, c.p)) : Vec2f(0, 0);
        for (int k = 0; k < 3; k++) x.UV[3 * i + k] = uv;
      });
    }
    if (ht) { x.tag.resize(x.F.size()); for (size_t i = 0; i < x.F.size(); i++) if (srcFace[i] < 0) x.tag[i] = -1; }
  };
  std::vector<int> sf(r.F.size(), -1);
  std::iota(sf.begin(), sf.begin() + nf0, 0);

  if (!(drain > 0)) {
    fillNew(r, sf, nv0);
    if (hn) computeNormals(r);
    m = std::move(r);
    report(p, 1, "Fertig");
    return;
  }

  // ---- Ablaufloch: senkrecht unter der tiefsten Stelle jedes Hohlraums ----
  report(p, 0.82f, "Ablaufloch wird gebohrt");
  manifold::MeshGL64 g;
  g.numProp = 3;
  g.vertProperties.reserve(3 * r.V.size());
  for (auto& v : r.V) { g.vertProperties.push_back(v.x()); g.vertProperties.push_back(v.y()); g.vertProperties.push_back(v.z()); }
  g.triVerts.reserve(3 * r.F.size());
  for (auto& f : r.F) for (int k = 0; k < 3; k++) g.triVerts.push_back(f[k]);
  g.faceID.resize(r.F.size());
  std::iota(g.faceID.begin(), g.faceID.end(), 0);
  const uint32_t id = manifold::Manifold::ReserveIDs(1);
  g.runOriginalID = {id};
  g.runIndex = {0, 3 * r.F.size()};
  manifold::Manifold body(g);
  if (body.Status() != manifold::Manifold::Error::NoError) throw Error("Aushöhlen: Das Netz enthält fehlerhafte Verbindungen. Bitte zuerst reparieren.");
  std::vector<manifold::Manifold> drills{body};
  for (auto& c : cavM) {
    size_t lowest = 0;
    for (size_t i = 1; i < c.V.size(); i++) if (c.V[i].z() < c.V[lowest].z()) lowest = i;
    // Mitte des Bereichs um den tiefsten Punkt
    const float zc = c.V[lowest].z();
    Vec3d s = Vec3d::Zero();
    int k = 0;
    for (auto& v : c.V) if (v.z() < zc + 0.25f * wall && (v - c.V[lowest]).norm() < 3 * drain) { s += v.cast<double>(); k++; }
    Vec3f q = (s / std::max(1, k)).cast<float>();
    const MeshIndex ci(c);
    RayHit up = ci.raycast(Vec3f(q.x(), q.y(), zc - wall), Vec3f::UnitZ());
    if (up.face < 0) { q = c.V[lowest]; up = RayHit(); }
    const float floorZ = up.face >= 0 ? up.p.z() : zc;
    const RayHit roof = ci.raycast(Vec3f(q.x(), q.y(), floorZ + 0.05f * wall), Vec3f::UnitZ());
    const float head = roof.face >= 0 ? roof.t : wall;
    const RayHit down = idx.raycast(Vec3f(q.x(), q.y(), floorZ), -Vec3f::UnitZ());
    const float bottom = down.face >= 0 ? down.p.z() : box.lo.z();
    const float z0 = bottom - 0.6f * drain - 0.5f * wall, z1 = floorZ + std::min(0.7f * head, std::max(wall, drain));
    drills.push_back(manifold::Manifold::Cylinder(z1 - z0, 0.5 * drain, 0.5 * drain, manifold::CircularQuality{48}).Translate({q.x(), q.y(), z0}));
  }
  manifold::Manifold res = manifold::Manifold::BatchBoolean(drills, manifold::OpType::Subtract);
  if (res.Status() != manifold::Manifold::Error::NoError || res.IsEmpty()) throw Error("Aushöhlen: Das Ablaufloch konnte nicht erzeugt werden.");
  const manifold::MeshGL64 gr = res.GetMeshGL64();
  Mesh x;
  x.V.resize(gr.NumVert());
  for (size_t i = 0; i < x.V.size(); i++) { const double* v = &gr.vertProperties[i * gr.numProp]; x.V[i] = Vec3f((float)v[0], (float)v[1], (float)v[2]); }
  std::vector<int> merge(x.V.size());
  std::iota(merge.begin(), merge.end(), 0);
  for (size_t i = 0; i < gr.mergeFromVert.size(); i++) merge[gr.mergeFromVert[i]] = (int)gr.mergeToVert[i];
  x.F.resize(gr.NumTri());
  std::vector<int> xs(x.F.size(), -1);
  for (size_t run = 0; run < gr.NumRun(); run++) {
    const size_t a = gr.runIndex[run] / 3, b = run + 1 < gr.runIndex.size() ? gr.runIndex[run + 1] / 3 : gr.NumTri();
    for (size_t t = a; t < b; t++) if (gr.runOriginalID[run] == id && t < gr.faceID.size() && gr.faceID[t] < nf0) xs[t] = (int)gr.faceID[t];
  }
  for (size_t t = 0; t < x.F.size(); t++) for (int k = 0; k < 3; k++) x.F[t][k] = merge[gr.triVerts[3 * t + k]];
  fillNew(x, xs, 0);
  if (hu || ht)
    parallelFor(x.F.size(), 512, [&](size_t t) {
      if (xs[t] < 0) return;
      if (ht) x.tag[t] = src.tag[xs[t]];
      if (hu) for (int k = 0; k < 3; k++) x.UV[3 * t + k] = uvOf(xs[t], cornerWeights(xs[t], x.V[x.F[t][k]]));
    });
  x.texture = src.texture;
  compact(x);
  if (hn) computeNormals(x);
  LOGI("print", "Ausgehöhlt: Wand %.2f mm, %zu Hohlräume, %zu -> %zu Dreiecke", wall, parts.size(), nf0, x.F.size());
  m = std::move(x);
  report(p, 1, "Fertig");
}
}  // namespace scany
