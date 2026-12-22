// Poisson-Oberfläche aus Punktwolke: Vorbereitung, Beschneiden schlecht belegter Bereiche, Farben, Orientierung.
#include <cmath>
#include "geom/mesh_ops.h"
#include "geom/topology.h"

namespace scany {
using namespace topo;
namespace {

// Bereiche mit geringer Abtastdichte entfernen (wie SurfaceTrimmer): Dichte glätten, Inseln umwidmen, an der Isolinie schneiden
void trimByDensity(Mesh& m, std::vector<float> d, float trim) {
  Neighbors nb = vertexNeighbors(m.F, m.V.size(), false);
  std::vector<float> t(d.size());
  for (float& x : d) if (!std::isfinite(x)) x = 0;  // keine Abtastung in der Nähe
  for (int it = 0; it < 5; it++) {
    parallelFor(d.size(), 4096, [&](size_t v) {
      float s = d[v], w = 1;
      for (uint32_t i = nb.off[v]; i < nb.off[v + 1]; i++) { s += d[nb.v[i]]; w++; }
      t[v] = s / w;
    });
    d.swap(t);
  }
  float hi = -1e30f;
  for (float& x : d) { x -= trim; hi = std::max(hi, x); }
  if (hi <= 0) return;  // alles unter der Schwelle: lieber unbeschnitten als leer
  // kleine Inseln (< 0,1 % der Fläche) der jeweils anderen Klasse zuschlagen
  UnionFind uf(m.V.size());
  for (auto& f : m.F) for (int i = 0; i < 3; i++) if ((d[f[i]] >= 0) == (d[f[(i + 1) % 3]] >= 0)) uf.unite(f[i], f[(i + 1) % 3]);
  std::vector<double> area(m.V.size(), 0);
  double total = 0;
  for (auto& f : m.F) {
    double a = (m.V[f[1]] - m.V[f[0]]).cross(m.V[f[2]] - m.V[f[0]]).norm();
    total += a;
    for (int i = 0; i < 3; i++) area[uf.find(f[i])] += a / 3;
  }
  double biggest = 0;
  for (size_t v = 0; v < d.size(); v++) if (uf.find((int)v) == (int)v && d[v] >= 0) biggest = std::max(biggest, area[v]);
  for (size_t v = 0; v < d.size(); v++) {
    double a = area[uf.find((int)v)];
    if (a < 0.001 * total && !(d[v] >= 0 && a >= biggest)) d[v] = d[v] >= 0 ? -1e-3f : 1e-3f;
  }
  // Schnittpunkte dicht an einem Eckpunkt auf diesen legen -> keine Splitterdreiecke
  std::vector<uint8_t> on(m.V.size(), 0);
  for (auto& f : m.F)
    for (int i = 0; i < 3; i++) {
      int a = f[i], b = f[(i + 1) % 3];
      if (d[a] * d[b] >= 0) continue;
      float s = d[a] / (d[a] - d[b]);
      if (s < 0.15f) { d[a] = 0; on[a] = 1; }
      else if (s > 0.85f) { d[b] = 0; on[b] = 1; }
    }
  clipField(m, d, on, nullptr, nullptr);
}

}  // namespace

Mesh poissonMesh(const PointCloud& in, const PoissonOptions& o, const Progress& p) {
  if (in.size() < 10) throw Error("Zu wenige Punkte für die Oberflächenberechnung.");
  report(p, 0, "Oberfläche wird berechnet");
  PointCloud tmp;
  const PointCloud* c = &in;
  if (in.N.size() != in.P.size()) {
    tmp.P = in.P;
    tmp.C = in.C;
    tmp.C.resize(in.C.size() == in.P.size() ? in.P.size() : 0);
    estimateNormals(tmp, 16, nullptr, [&](float f, const char* s) { return !p || p(0.2f * f, s); });
    c = &tmp;
  }
  report(p, 0.2f, "Oberfläche wird berechnet");
  Mesh m;
  std::vector<float> dens;
  int depth = std::clamp(o.depth, 4, 12);
  try {
    poissonSolve(*c, depth, std::max(0.f, o.pointWeight), threadCount(), m, dens);
  } catch (const Cancelled&) { throw; }
  catch (const std::bad_alloc&) { throw Error("Zu wenig Speicher für diese Auflösung. Bitte eine geringere Detailstufe wählen."); }
  catch (const std::exception&) { throw Error("Die Oberfläche konnte nicht berechnet werden."); }
  if (m.F.empty()) throw Error("Aus diesen Punkten konnte keine Oberfläche berechnet werden.");
  report(p, 0.8f, "Oberfläche wird beschnitten");
  dens.resize(m.V.size(), (float)depth);
  // Orientierung mit den Normalen der Wolke abgleichen (Stichprobe)
  PointIndex idx(c->P);
  {
    size_t step = std::max<size_t>(1, m.F.size() / 4000);
    double vote = 0;
    for (size_t f = 0; f < m.F.size(); f += step) {
      Vec3f g = (m.V[m.F[f][0]] + m.V[m.F[f][1]] + m.V[m.F[f][2]]) / 3;
      int i = idx.nearest(g);
      if (i >= 0 && finite(c->N[i])) vote += faceNormal(m, (int)f).dot(c->N[i]);
    }
    if (vote < 0) for (size_t f = 0; f < m.F.size(); f++) flipFace(m, (int)f);
  }
  if (o.trim > 0) {
    trimByDensity(m, dens, o.trim);
    repairMesh(m);
  } else {
    size_t bad = 0;
    auto adj = adjacency(m.F, m.V.size(), &bad);
    if (bad) repairMesh(m);
    // Offene Vorlagen (z. B. eine Wand) können den Rechenwürfel verlassen -> dort eben abschließen
    if (bad || std::find(adj.begin(), adj.end(), -1) != adj.end()) fillHoles(m, 0, HoleFill::Flat);
  }
  report(p, 0.9f, "Farben werden übertragen");
  if (o.color && c->C.size() == c->P.size() && !c->C.empty()) {
    m.C.resize(m.V.size());
    parallelRange(m.V.size(), 512, [&](size_t a, size_t b) {
      std::vector<int> id;
      std::vector<float> d2;
      for (size_t v = a; v < b; v++) {
        idx.knn(m.V[v], 6, id, d2);
        float s[3] = {0, 0, 0}, w = 0, r = d2.empty() ? 1 : d2.back() + 1e-12f;
        for (size_t i = 0; i < id.size(); i++) {
          float k = std::exp(-3 * d2[i] / r);
          for (int q = 0; q < 3; q++) s[q] += k * c->C[id[i]][q];
          w += k;
        }
        for (int q = 0; q < 3; q++) m.C[v][q] = w > 0 ? (uint8_t)std::lround(s[q] / w) : 200;
        m.C[v][3] = 255;
      }
    });
  }
  computeNormals(m);
  report(p, 1, "Oberfläche fertig");
  return m;
}

}  // namespace scany
