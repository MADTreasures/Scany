// Glätten (Taubin, bilateral), Schärfen, Stachel entfernen.
#include <cmath>
#include "geom/mesh_ops.h"
#include "geom/topology.h"

namespace scany {
using namespace topo;
namespace {

struct Weighted { Neighbors nb; std::vector<float> w; };  // Gewichte normiert auf Summe 1

// Kotangens-Gewichte (begrenzt, damit schmale Dreiecke nicht dominieren), gemischt mit Gleichgewicht.
// Randpunkte sehen nur ihre Nachbarn auf der Randkurve.
Weighted laplaceWeights(const Mesh& m) {
  Weighted r;
  size_t nV = m.V.size();
  auto b = edgeBuckets(m.F, nV);
  auto& nb = r.nb;
  nb.boundary.assign(nV, 0);
  forEachEdge(b, [&](int a, int c, const EdgeBuckets::E*, int n) { if (n == 1) nb.boundary[a] = nb.boundary[c] = 1; });
  nb.off.assign(nV + 1, 0);
  auto use = [&](int a, int n) { return !nb.boundary[a] || n == 1; };
  forEachEdge(b, [&](int a, int c, const EdgeBuckets::E*, int n) { nb.off[a + 1] += use(a, n); nb.off[c + 1] += use(c, n); });
  for (size_t v = 0; v < nV; v++) nb.off[v + 1] += nb.off[v];
  nb.v.resize(nb.off[nV]);
  r.w.resize(nb.off[nV]);
  std::vector<uint32_t> pos(nb.off.begin(), nb.off.end() - 1);
  forEachEdge(b, [&](int a, int c, const EdgeBuckets::E* e, int n) {
    float w = 0;
    for (int i = 0; i < n; i++) {
      const Vec3f& o = m.V[m.F[e[i].h / 3][(e[i].h + 2) % 3]];
      Vec3f x = m.V[a] - o, y = m.V[c] - o;
      float cr = x.cross(y).norm();
      w += cr > 1e-20f ? std::clamp(x.dot(y) / cr, 0.f, 3.f) : 0.f;
    }
    w = n == 1 ? 1.f : 0.5f * w + 0.25f;
    if (use(a, n)) { nb.v[pos[a]] = c; r.w[pos[a]++] = w; }
    if (use(c, n)) { nb.v[pos[c]] = a; r.w[pos[c]++] = w; }
  });
  parallelFor(nV, 4096, [&](size_t v) {
    float s = 0;
    for (uint32_t i = nb.off[v]; i < nb.off[v + 1]; i++) s += r.w[i];
    if (s > 0) for (uint32_t i = nb.off[v]; i < nb.off[v + 1]; i++) r.w[i] /= s;
  });
  return r;
}

void step(const Weighted& W, const std::vector<Vec3f>& in, std::vector<Vec3f>& out, float k, const std::vector<uint8_t>* mask) {
  parallelFor(in.size(), 4096, [&](size_t v) {
    uint32_t a = W.nb.off[v], b = W.nb.off[v + 1];
    if (a == b || (mask && !(*mask)[v]) || (W.nb.boundary[v] && b - a != 2)) { out[v] = in[v]; return; }
    Vec3f s = Vec3f::Zero();
    for (uint32_t i = a; i < b; i++) s += W.w[i] * (in[W.nb.v[i]] - in[v]);
    out[v] = in[v] + k * s;
  });
}

const std::vector<uint8_t>* checkMask(const Mesh& m, const std::vector<uint8_t>* mask) {
  if (mask && mask->size() != m.V.size()) throw Error("Interner Fehler: Auswahl passt nicht zum Netz.");
  return mask;
}

}  // namespace

void smoothTaubin(Mesh& m, int iterations, float lambda, float mu, const std::vector<uint8_t>* mask, const Progress& p) {
  if (m.empty() || iterations <= 0) return;
  checkMask(m, mask);
  report(p, 0, "Netz wird geglättet");
  Weighted W = laplaceWeights(m);
  std::vector<Vec3f> t(m.V.size());
  for (int i = 0; i < iterations; i++) {
    report(p, (float)i / iterations, "Netz wird geglättet");
    step(W, m.V, t, lambda, mask);
    step(W, t, m.V, mu, mask);
  }
  if (!m.N.empty()) computeNormals(m);
  report(p, 1, "Netz geglättet");
}

void smoothBilateral(Mesh& m, int iterations, float strength, const std::vector<uint8_t>* mask, const Progress& p) {
  if (m.empty() || iterations <= 0 || !(strength > 0)) return;
  checkMask(m, mask);
  strength = std::min(strength, 1.f);
  report(p, 0, "Netz wird geglättet");
  size_t nF = m.F.size(), nV = m.V.size();
  Corners vc = vertexCorners(m.F, nV);
  std::vector<uint8_t> bnd = vertexNeighbors(m.F, nV, true).boundary;
  float sc = 1.5f * (float)meanEdgeLength(m), ic = 1 / (2 * sc * sc + 1e-30f);
  // Normalenabstand, ab dem eine Kante als Merkmal gilt: 0.2 (≈ 12°) .. 0.65 (≈ 38°)
  float ss = 0.2f + 0.45f * strength, is = 1 / (2 * ss * ss);
  std::vector<Vec3f> n(nF), g(nF), cen(nF), out(nF);
  std::vector<float> area(nF);
  auto geometry = [&](std::vector<Vec3f>& N) {
    parallelFor(nF, 4096, [&](size_t f) {
      auto& t = m.F[f];
      Vec3f x = (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]);
      float l = x.norm();
      N[f] = l > 1e-30f ? Vec3f(x / l) : Vec3f(Vec3f::Zero());
      area[f] = 0.5f * l;
      cen[f] = (m.V[t[0]] + m.V[t[1]] + m.V[t[2]]) / 3;
    });
  };
  auto ring = [&](size_t f, auto&& fn) {
    for (int k = 0; k < 3; k++) {
      int v = m.F[f][k], nx = m.F[f][(k + 1) % 3];
      for (uint32_t i = vc.off[v]; i < vc.off[v + 1]; i++) {
        int q = vc.c[i] / 3;
        if (q == (int)f) continue;
        auto& t = m.F[q];
        if (t[0] == nx || t[1] == nx || t[2] == nx) continue;  // Kantennachbar kommt bei der nächsten Ecke
        fn(q);
      }
    }
  };
  geometry(n);
  const int inner = 8;
  for (int it = 0; it < iterations; it++) {
    report(p, (float)it / iterations, "Netz wird geglättet");
    // Führungsnormale: gleichmäßigste Umgebung (nach Zhang et al., Guided Mesh Normal Filtering, vereinfacht):
    // je Eckpunkt mittlere Normale + Streuung, das Dreieck nimmt den ruhigsten seiner Eckpunkte.
    std::vector<Vec3f> vn(nV);
    std::vector<float> spread(nV);
    parallelFor(nV, 4096, [&](size_t v) {
      Vec3f s = Vec3f::Zero();
      for (uint32_t i = vc.off[v]; i < vc.off[v + 1]; i++) s += area[vc.c[i] / 3] * n[vc.c[i] / 3];
      float l = s.norm();
      vn[v] = l > 0 ? Vec3f(s / l) : s;
      float d = 0, w = 0;
      for (uint32_t i = vc.off[v]; i < vc.off[v + 1]; i++) {
        int f = vc.c[i] / 3;
        d += area[f] * (1 - n[f].dot(vn[v]));
        w += area[f];
      }
      spread[v] = w > 0 ? d / w : 1;
    });
    parallelFor(nF, 2048, [&](size_t f) {
      float best = 1e30f;
      Vec3f bn = n[f];
      auto test = [&](int v) {
        float s = spread[v] + 0.15f * (1 - vn[v].dot(n[f]));
        if (s < best) { best = s; bn = vn[v]; }
      };
      for (int k = 0; k < 3; k++) test(m.F[f][k]);
      ring(f, [&](int q) { for (int k = 0; k < 3; k++) test(m.F[q][k]); });
      g[f] = bn;
    });
    parallelFor(nF, 2048, [&](size_t f) {
      Vec3f s = area[f] * n[f];
      ring(f, [&](int q) {
        float dc = (cen[q] - cen[f]).squaredNorm(), dn = (g[q] - g[f]).squaredNorm();
        float e = dc * ic + dn * is;
        if (e < 12) s += area[q] * std::exp(-e) * n[q];
      });
      float l = s.norm();
      out[f] = l > 1e-30f ? Vec3f(s / l) : n[f];
    });
    n.swap(out);
    if (it % 2 == 0 && it + 1 < iterations) continue;  // Punkte nach je zwei Filterschritten nachführen
    // Eckpunkte an die gefilterten Normalen anpassen (Sun et al. 2007)
    std::vector<Vec3f> V(nV);
    for (int k = 0; k < inner; k++) {
      parallelFor(nF, 4096, [&](size_t f) { cen[f] = (m.V[m.F[f][0]] + m.V[m.F[f][1]] + m.V[m.F[f][2]]) / 3; });
      parallelFor(nV, 4096, [&](size_t v) {
        V[v] = m.V[v];
        if ((mask && !(*mask)[v]) || vc.off[v] == vc.off[v + 1]) return;
        Vec3f s = Vec3f::Zero();
        for (uint32_t i = vc.off[v]; i < vc.off[v + 1]; i++) {
          int f = vc.c[i] / 3;
          s += n[f] * n[f].dot(cen[f] - m.V[v]);
        }
        float c = (float)(vc.off[v + 1] - vc.off[v]);
        V[v] += s / (bnd[v] ? 2 * c : c);
      });
      m.V.swap(V);
    }
    std::vector<Vec3f> tmp(nF);
    geometry(tmp);  // nur Flächen und Schwerpunkte aktualisieren, gefilterte Normalen weiterverwenden
  }
  if (!m.N.empty()) computeNormals(m);
  report(p, 1, "Netz geglättet");
}

// Unscharf maskieren: Abstand zur geglätteten Fläche in Normalenrichtung verstärken
void sharpenMesh(Mesh& m, float amount) {
  if (m.empty() || !(amount > 0)) return;
  Mesh s;
  s.V = m.V;
  s.F = m.F;
  Weighted W = laplaceWeights(m);
  std::vector<Vec3f> t(m.V.size());
  for (int i = 0; i < 6; i++) { step(W, s.V, t, 0.5f, nullptr); s.V.swap(t); }
  computeNormals(s);
  float lim = 0.5f * (float)meanEdgeLength(m);
  parallelFor(m.V.size(), 4096, [&](size_t v) {
    if (W.nb.boundary[v] || W.nb.off[v] == W.nb.off[v + 1]) return;
    float d = amount * (m.V[v] - s.V[v]).dot(s.N[v]);
    m.V[v] += std::clamp(d, -lim, lim) * s.N[v];
  });
  if (!m.N.empty()) computeNormals(m);
}

int removeSpikes(Mesh& m, float sensitivity) {
  if (m.empty()) return 0;
  sensitivity = std::clamp(sensitivity, 0.f, 1.f);
  Neighbors nb = vertexNeighbors(m.F, m.V.size(), false);
  size_t nV = m.V.size();
  std::vector<uint8_t> moved(nV, 0), spike(nV);
  std::vector<float> dev(nV), len(nV);
  float k = 12 - 9 * sensitivity;            // Vielfaches der ortsüblichen Abweichung
  float rel = 0.9f - 0.55f * sensitivity;    // Mindestabweichung relativ zur Kantenlänge
  for (int it = 0; it < 6; it++) {
    parallelFor(nV, 2048, [&](size_t v) {
      uint32_t a = nb.off[v], b = nb.off[v + 1];
      dev[v] = len[v] = 0;
      if (b - a < 3) return;
      Vec3f c = Vec3f::Zero();
      for (uint32_t i = a; i < b; i++) c += m.V[nb.v[i]];
      c /= (float)(b - a);
      dev[v] = (m.V[v] - c).norm();
      // Kantenlänge der Umgebung ohne den Punkt selbst (Stachel hat lange Kanten)
      float s = 0;
      int n = 0;
      for (uint32_t i = a; i < b; i++) for (uint32_t j = i + 1; j < b; j++) { s += (m.V[nb.v[i]] - m.V[nb.v[j]]).norm(); n++; }
      len[v] = n ? 0.6f * s / n : 0;
    });
    size_t cnt = 0;
    parallelFor(nV, 2048, [&](size_t v) {
      spike[v] = 0;
      uint32_t a = nb.off[v], b = nb.off[v + 1];
      if (b - a < 3 || nb.boundary[v]) return;
      float o[24];
      int n = 0;
      for (uint32_t i = a; i < b && n < 24; i++) o[n++] = dev[nb.v[i]];
      // Median der Nachbarn; die Nachbarn eines Stachels sind selbst nur um 1/Valenz mitgezogen
      std::nth_element(o, o + n / 2, o + n);
      float med = std::max(o[n / 2] - dev[v] / (b - a), 0.02f * len[v]);
      spike[v] = dev[v] > rel * len[v] && dev[v] > k * med;
      if (!spike[v]) return;
      for (uint32_t i = a; i < b; i++) if (dev[nb.v[i]] > dev[v]) { spike[v] = 0; return; }  // nur die Spitze selbst
    });
    std::vector<Vec3f> V(m.V);
    for (size_t v = 0; v < nV; v++) {
      if (!spike[v]) continue;
      Vec3f c = Vec3f::Zero();
      for (uint32_t i = nb.off[v]; i < nb.off[v + 1]; i++) c += m.V[nb.v[i]];
      V[v] = c / (float)(nb.off[v + 1] - nb.off[v]);
      moved[v] = 1;
      cnt++;
    }
    m.V.swap(V);
    if (!cnt) break;
  }
  int n = 0;
  for (uint8_t x : moved) n += x;
  if (n && !m.N.empty()) computeNormals(m);
  return n;
}

}  // namespace scany
