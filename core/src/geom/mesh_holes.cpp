// Löcher finden und schließen: Triangulierung minimaler Güte (Liepa), Verfeinerung auf Umgebungsdichte,
// anschließend biharmonische Glättung (Smooth) bzw. Minimalfläche (Flat).
#include <Eigen/SparseCholesky>
#include <cmath>
#include "geom/tri_topo.h"
#include "manifold/polygon.h"

namespace scany {
using namespace topo;
namespace {

constexpr int kLiepaMax = 200;
constexpr size_t kMaxPatchFaces = 60000;

struct Hole {
  std::vector<int> L;            // Randpunkte in Umlaufrichtung der NEUEN Dreiecke
  std::vector<Vec3f> outerN;     // Normale des Nachbardreiecks an Kante i -> i+1
  std::vector<uint8_t> have;     // Kante i im Netz gefunden
  std::vector<uint64_t> chords;  // bereits vorhandene Verbindungen zwischen Randpunkten (sortiert)
  std::vector<int> ring;         // angrenzende Dreiecke
  std::vector<Vec2f> uv;
  bool dupTri = false, stale = false;
  // Ergebnis
  Mesh patch;                    // Punkte 0..n-1 = Rand
  static uint64_t key(int a, int b) { return (uint64_t)std::min(a, b) << 32 | (uint32_t)std::max(a, b); }
  bool forbidden(int a, int b) const { return std::binary_search(chords.begin(), chords.end(), key(a, b)); }
};

// Dynamische Programmierung über P[ids]: minimiert (größter Knick, Fläche). false = keine gültige Lösung.
bool liepa(const std::vector<Vec3f>& P, const Hole& h, const std::vector<int>& ids, std::vector<Vec3i>& out) {
  int n = (int)ids.size(), N = (int)h.L.size();
  if (n < 3) return true;
  struct W { float ang, area; };
  const float inf = 1e30f;
  std::vector<W> w((size_t)n * n, {inf, inf});
  std::vector<int> best((size_t)n * n, -1);
  std::vector<Vec3f> nrm((size_t)n * n, Vec3f::Zero());
  auto at = [&](int i, int j) { return (size_t)i * n + j; };
  auto isRim = [&](int i, int j) { return (ids[i] + 1) % N == ids[j]; };
  for (int i = 0; i + 1 < n; i++) {
    w[at(i, i + 1)] = {0, 0};
    if (isRim(i, i + 1)) nrm[at(i, i + 1)] = h.outerN[ids[i]];
  }
  Vec3f closing = isRim(n - 1, 0) ? h.outerN[ids[n - 1]] : Vec3f(Vec3f::Zero());
  for (int len = 2; len < n; len++)
    for (int i = 0; i + len < n; i++) {
      int k = i + len;
      bool last = i == 0 && k == n - 1;
      if (!last && h.forbidden(ids[i], ids[k])) continue;
      W bw{inf, inf};
      int bm = -1;
      Vec3f bn = Vec3f::Zero();
      const Vec3f &A = P[ids[i]], &C = P[ids[k]];
      for (int m = i + 1; m < k; m++) {
        const W &l = w[at(i, m)], &r = w[at(m, k)];
        float ang = std::max(l.ang, r.ang);
        if (ang > bw.ang) continue;
        Vec3f q = (P[ids[m]] - A).cross(C - A);
        float a2 = q.norm(), area = l.area + r.area + 0.5f * a2;
        if (a2 > 1e-20f) {
          q /= a2;
          ang = std::max(ang, 1 - q.dot(nrm[at(i, m)]));  // Nullnormale -> neutraler Wert 1
          ang = std::max(ang, 1 - q.dot(nrm[at(m, k)]));
          if (last) ang = std::max(ang, 1 - q.dot(closing));
        } else ang = std::max(ang, 1.f);
        if (ang < bw.ang - 1e-5f || (ang <= bw.ang + 1e-5f && area < bw.area)) { bw = {ang, area}; bm = m; bn = q; }
      }
      w[at(i, k)] = bw;
      best[at(i, k)] = bm;
      nrm[at(i, k)] = bn;
    }
  if (best[at(0, n - 1)] < 0) return false;
  std::vector<std::pair<int, int>> st{{0, n - 1}};
  while (!st.empty()) {
    auto [i, k] = st.back();
    st.pop_back();
    if (k - i < 2) continue;
    int m = best[at(i, k)];
    if (m < 0) return false;
    out.push_back(Vec3i(ids[i], ids[m], ids[k]));
    st.push_back({i, m});
    st.push_back({m, k});
  }
  return true;
}

// Fächer um einen neuen Mittelpunkt – topologisch immer zulässig
void centerFan(std::vector<Vec3f>& P, const std::vector<int>& ids, std::vector<Vec3i>& out) {
  Vec3f c = Vec3f::Zero();
  for (int i : ids) c += P[i];
  int v = (int)P.size();
  P.push_back(c / (float)ids.size());
  for (size_t i = 0; i < ids.size(); i++) out.push_back(Vec3i(ids[i], ids[(i + 1) % ids.size()], v));
}

Vec3f newell(const std::vector<Vec3f>& P, size_t n) {
  Vec3f s = Vec3f::Zero();
  for (size_t i = 1; i + 1 < n; i++) s += (P[i] - P[0]).cross(P[i + 1] - P[0]);
  return s;
}

// Große Schleifen: ebene Triangulierung, falls die Projektion ein einfaches Polygon ist
bool planar(const std::vector<Vec3f>& P, const Hole& h, std::vector<Vec3i>& out) {
  size_t n = h.L.size();
  Vec3f nn = newell(P, n);
  if (!(nn.norm() > 0)) return false;
  nn.normalize();
  Vec3f u = nn.unitOrthogonal(), v = nn.cross(u);
  manifold::SimplePolygonIdx poly(n);
  for (size_t i = 0; i < n; i++) poly[i] = {{(double)u.dot(P[i] - P[0]), (double)v.dot(P[i] - P[0])}, (int)i};
  std::vector<manifold::ivec3> t;
  try { t = manifold::TriangulateIdx({poly}); } catch (const std::exception&) { return false; }
  if (t.size() != n - 2) return false;
  double sum = 0, neg = 0;
  for (auto& f : t) {
    auto a = poly[f[0]].pos, b = poly[f[1]].pos, c = poly[f[2]].pos;
    double s = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    (s < 0 ? neg : sum) += s;
    for (int k = 0; k < 3; k++) {
      int x = f[k], y = f[(k + 1) % 3];
      if ((x + 1) % (int)n != y && h.forbidden(x, y)) return false;
    }
  }
  if (-neg > 1e-6 * sum) return false;
  for (auto& f : t) out.push_back(Vec3i(f[0], f[1], f[2]));
  return true;
}

void triangulate(Hole& h) {
  auto &P = h.patch.V;
  auto &F = h.patch.F;
  int n = (int)h.L.size();
  std::vector<int> all(n);
  for (int i = 0; i < n; i++) all[i] = i;
  if (n == 3 && h.dupTri) { centerFan(P, all, F); return; }
  if (n <= kLiepaMax) {
    if (!liepa(P, h, all, F)) { F.clear(); centerFan(P, all, F); }
    return;
  }
  if (planar(P, h, F)) return;
  F.clear();
  // Vergröberte Schleife lösen, danach die Zwischenpunkte je grobem Dreieck einsetzen
  std::vector<double> s(n + 1, 0);
  for (int i = 0; i < n; i++) s[i + 1] = s[i] + (P[(i + 1) % n] - P[i]).norm();
  std::vector<int> coarse;
  int K = 160;
  for (int i = 0, k = 0; i < n; i++)
    if (s[i] >= s[n] * k / K) { coarse.push_back(i); while (k < K && s[n] * k / K <= s[i]) k++; }
  std::vector<Vec3i> cf;
  if (!liepa(P, h, coarse, cf)) { centerFan(P, all, F); return; }
  std::vector<int> at(n, -1);
  for (size_t i = 0; i < coarse.size(); i++) at[coarse[i]] = (int)i;
  int nc = (int)coarse.size();
  for (auto& t : cf) {
    std::vector<int> poly;
    for (int k = 0; k < 3; k++) {
      int a = t[k], b = t[(k + 1) % 3];
      poly.push_back(a);
      if ((at[a] + 1) % nc == at[b]) for (int i = (a + 1) % n; i != b; i = (i + 1) % n) poly.push_back(i);
    }
    // aufsteigend rotieren, damit der Rand (n-1 -> 0) am Listenende liegt
    std::rotate(poly.begin(), std::min_element(poly.begin(), poly.end()), poly.end());
    std::vector<Vec3i> f;
    if (poly.size() > 600 || !liepa(P, h, poly, f)) { f.clear(); centerFan(P, poly, f); }
    F.insert(F.end(), f.begin(), f.end());
  }
}

using Sparse = Eigen::SparseMatrix<double>;
using Trip = Eigen::Triplet<double>;

// Kotangens-Gewichte je Kante; für (fast) Delaunay-Netze nicht negativ, Rest wird begrenzt
template <class Fn>
void cotEdges(const std::vector<Vec3f>& V, const std::vector<Vec3i>& F, Fn&& fn) {
  auto b = edgeBuckets(F, V.size());
  forEachEdge(b, [&](int a, int c, const EdgeBuckets::E* e, int n) {
    double w = 0;
    for (int i = 0; i < n; i++) {
      const Vec3f& o = V[F[e[i].h / 3][(e[i].h + 2) % 3]];
      Vec3d x = (V[a] - o).cast<double>(), y = (V[c] - o).cast<double>();
      w += x.dot(y) / std::max(x.cross(y).norm(), 1e-12);
    }
    fn(a, c, std::clamp(w * 0.5, 1e-3, 20.0));
  });
}

// Harmonische Fortsetzung der Randwerte ins Innere (Minimalfläche bzw. Farbverlauf)
bool solveHarmonic(const Mesh& pm, int nb, Eigen::MatrixXd& X) {
  int ni = (int)pm.V.size() - nb;
  if (ni <= 0) return true;
  std::vector<Trip> tr;
  Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(ni, X.cols());
  std::vector<double> diag(ni, 0);
  cotEdges(pm.V, pm.F, [&](int a, int c, double w) {
    for (int k = 0; k < 2; k++, std::swap(a, c)) {
      if (a < nb) continue;
      diag[a - nb] += w;
      if (c >= nb) tr.emplace_back(a - nb, c - nb, -w);
      else rhs.row(a - nb) += w * X.row(c);
    }
  });
  for (int i = 0; i < ni; i++) tr.emplace_back(i, i, diag[i] + 1e-12);
  Sparse A(ni, ni);
  A.setFromTriplets(tr.begin(), tr.end());
  Eigen::SimplicialLDLT<Sparse> s(A);
  if (s.info() != Eigen::Success) return false;
  Eigen::MatrixXd r = s.solve(rhs);
  if (!r.allFinite()) return false;
  X.bottomRows(ni) = r;
  return true;
}

// Dünne-Platten-Energie über Einsatz + Randpunkte; der äußere Nachbarring gibt die Tangente vor
bool fair(const Mesh& m, const Hole& h, Mesh& pm) {
  int nb = (int)h.L.size(), np = (int)pm.V.size(), ni = np - nb;
  if (ni <= 0) return true;
  std::vector<Vec3f> V(pm.V);
  std::vector<Vec3i> F(pm.F);
  std::vector<std::pair<int, int>> map;  // global -> lokal
  for (int i = 0; i < nb; i++) map.push_back({h.L[i], i});
  std::sort(map.begin(), map.end());
  std::vector<int> ext;
  auto local = [&](int g) {
    auto it = std::lower_bound(map.begin(), map.begin() + nb, std::make_pair(g, -1));
    if (it != map.begin() + nb && it->first == g) return it->second;
    auto e = std::lower_bound(ext.begin(), ext.end(), g);
    return np + (int)(e - ext.begin());
  };
  for (int f : h.ring) for (int k = 0; k < 3; k++) {
    auto it = std::lower_bound(map.begin(), map.end(), std::make_pair(m.F[f][k], -1));
    if (it == map.end() || it->first != m.F[f][k]) ext.push_back(m.F[f][k]);
  }
  std::sort(ext.begin(), ext.end());
  ext.erase(std::unique(ext.begin(), ext.end()), ext.end());
  for (int g : ext) V.push_back(m.V[g]);
  for (int f : h.ring) F.push_back(Vec3i(local(m.F[f][0]), local(m.F[f][1]), local(m.F[f][2])));
  int nAll = (int)V.size();
  Vec3f o = V[0];
  std::vector<double> area(nAll, 0), diag(np, 0);
  double sumA = 0;
  for (auto& t : F) {
    double a = (V[t[1]] - V[t[0]]).cross(V[t[2]] - V[t[0]]).cast<double>().norm() / 6;
    for (int k = 0; k < 3; k++) area[t[k]] += a;
    sumA += a;
  }
  double minA = 1e-3 * sumA * 3 / nAll + 1e-30, meanA = sumA * 3 / nAll + 1e-30;
  std::vector<Trip> tu;                              // Spalten: Unbekannte
  Eigen::MatrixXd known = Eigen::MatrixXd::Zero(np, 3);  // L_K * x_K
  auto pos = [&](int v) { return Eigen::RowVector3d((V[v] - o).cast<double>().transpose()); };
  cotEdges(V, F, [&](int a, int c, double w) {
    for (int k = 0; k < 2; k++, std::swap(a, c)) {
      if (a >= np) continue;
      diag[a] -= w;
      if (c >= nb && c < np) tu.emplace_back(a, c - nb, w);
      else known.row(a) += w * pos(c);
    }
  });
  for (int i = 0; i < np; i++) {
    if (i >= nb) tu.emplace_back(i, i - nb, diag[i]);
    else known.row(i) += diag[i] * pos(i);
  }
  Sparse L(np, ni);
  L.setFromTriplets(tu.begin(), tu.end());
  Eigen::VectorXd D(np);
  for (int i = 0; i < np; i++) D[i] = meanA / std::max(area[i], minA);
  Sparse DL = D.asDiagonal() * L;
  Sparse K = Sparse(L.transpose()) * DL;
  Eigen::SimplicialLDLT<Sparse> s(K);
  if (s.info() != Eigen::Success) return false;
  Eigen::MatrixXd x = s.solve(Eigen::MatrixXd(-(DL.transpose() * known)));
  if (!x.allFinite()) return false;
  // Ausreißer-Schutz: Lösung darf nicht weit aus der Umgebung herauslaufen
  BBox b;
  for (int i = 0; i < nb; i++) b.add(pm.V[i]);
  if (x.rowwise().norm().maxCoeff() > 3.0 * b.diag()) return false;
  for (int i = 0; i < ni; i++) pm.V[nb + i] = o + Vec3f(x.row(i).transpose().cast<float>());
  return true;
}

double patchArea(const Mesh& p) { return meshArea(p); }

void buildPatch(const Mesh& m, Hole& h, HoleFill mode) {
  int n = (int)h.L.size();
  Mesh& pm = h.patch;
  for (int g : h.L) pm.V.push_back(m.V[g]);
  triangulate(h);
  bool hasC = m.C.size() == m.V.size();
  // Zielgröße aus der Umgebung: Randkanten und angrenzende Dreiecke
  std::vector<float> len(n), size(n);
  for (int i = 0; i < n; i++) len[i] = (pm.V[(i + 1) % n] - pm.V[i]).norm();
  int win = std::min(4, (n - 1) / 2);
  for (int i = 0; i < n; i++) {
    float s = 0;
    for (int k = -win; k < win; k++) s += len[((i + k) % n + n) % n];
    size[i] = win ? s / (2 * win) : len[i];
  }
  double ringLen = 0;
  size_t cnt = 0;
  for (int f : h.ring) for (int k = 0; k < 3; k++) { ringLen += (m.V[m.F[f][k]] - m.V[m.F[f][(k + 1) % 3]]).norm(); cnt++; }
  float mean = cnt ? (float)(ringLen / cnt) : 0;
  for (auto& s : size) s = std::max(s, 0.5f * mean);
  auto refine = [&](int it) {
    if (n == 3 && h.dupTri) return;  // Mittelpunkt muss bleiben, sonst entsteht ein deckungsgleiches Dreieck
    double L = 0;
    for (float s : size) L += s;
    L /= n;
    double expect = patchArea(pm) / (0.433 * L * L + 1e-30);
    float k = expect > (double)kMaxPatchFaces ? (float)std::sqrt(expect / kMaxPatchFaces) : 1.f;
    RemeshParams rp;
    rp.size.resize(pm.V.size(), (float)L * k);
    for (int i = 0; i < n; i++) rp.size[i] = size[i] * k;
    rp.L = (float)L * k;
    rp.iterations = it;
    rp.lockBoundary = true;
    rp.features = false;
    rp.maxFaces = kMaxPatchFaces * 2;
    remeshCore(pm, rp);
  };
  if (pm.F.size() > 1) refine(4);
  int nb = n;
  if ((int)pm.V.size() > nb) {
    if (mode == HoleFill::Smooth) {
      double a0 = patchArea(pm);
      Mesh flat = pm;
      if (fair(m, h, pm)) {
        if (patchArea(pm) > 1.1 * a0) {  // stark gewölbt: Dreiecke wurden gestreckt -> erneut verfeinern
          Mesh first = pm;
          refine(3);
          if (!fair(m, h, pm)) pm = first;
        }
      } else pm = flat;
    } else {
      Vec3f nn = newell(pm.V, n).normalized();
      float off = 0;
      for (int i = 0; i < n; i++) off = std::max(off, std::fabs(nn.dot(pm.V[i] - pm.V[0])));
      BBox b;
      for (int i = 0; i < n; i++) b.add(pm.V[i]);
      if (off > 1e-4f * b.diag()) {
        Eigen::MatrixXd X(pm.V.size(), 3);
        for (size_t i = 0; i < pm.V.size(); i++) X.row(i) = (pm.V[i] - pm.V[0]).cast<double>().transpose();
        Vec3f o = pm.V[0];
        if (solveHarmonic(pm, nb, X)) for (size_t i = nb; i < pm.V.size(); i++) pm.V[i] = o + Vec3f(X.row(i).transpose().cast<float>());
      }
    }
  }
  if (hasC) {
    pm.C.assign(pm.V.size(), Rgba{200, 200, 200, 255});
    Eigen::MatrixXd X = Eigen::MatrixXd::Zero(pm.V.size(), 4);
    Eigen::RowVector4d avg(0, 0, 0, 0);
    for (int i = 0; i < n; i++) {
      pm.C[i] = m.C[h.L[i]];
      for (int k = 0; k < 4; k++) X(i, k) = pm.C[i][k];
      avg += X.row(i) / n;
    }
    for (size_t i = n; i < pm.V.size(); i++) X.row(i) = avg;
    solveHarmonic(pm, nb, X);
    for (size_t i = n; i < pm.V.size(); i++) for (int k = 0; k < 4; k++) pm.C[i][k] = (uint8_t)std::clamp(X(i, k) + 0.5, 0.0, 255.0);
  }
}

// Löcher mit paarweise verschiedenen Punkten in einem Durchgang schließen
int fillBatch(Mesh& m, std::vector<Hole>& hs, HoleFill mode, const Progress& p, float p0, float p1) {
  size_t nV = m.V.size();
  bool hasUV = !m.UV.empty() && m.UV.size() == m.F.size() * 3;
  std::vector<int> hid(nV, -1), pos(nV, -1);
  for (size_t i = 0; i < hs.size(); i++) {
    auto& h = hs[i];
    size_t n = h.L.size();
    h.outerN.assign(n, Vec3f::Zero());
    h.have.assign(n, 0);
    if (hasUV) h.uv.assign(n, Vec2f::Zero());
    for (size_t k = 0; k < n; k++) { hid[h.L[k]] = (int)i; pos[h.L[k]] = (int)k; }
  }
  for (size_t f = 0; f < m.F.size(); f++) {
    auto& t = m.F[f];
    int id[3] = {hid[t[0]], hid[t[1]], hid[t[2]]};
    if (id[0] < 0 && id[1] < 0 && id[2] < 0) continue;
    for (int k = 0; k < 3; k++) {
      if (id[k] < 0) continue;
      Hole& h = hs[id[k]];
      if (h.ring.empty() || h.ring.back() != (int)f) h.ring.push_back((int)f);
      if (hasUV) h.uv[pos[t[k]]] = m.UV[3 * f + k];
      int j = (k + 1) % 3;
      if (id[j] != id[k]) continue;
      int a = pos[t[k]], b = pos[t[j]], n = (int)h.L.size();
      h.chords.push_back(Hole::key(a, b));
      if ((b + 1) % n == a) { h.outerN[b] = faceNormal(m, (int)f); h.have[b]++; }  // Kante läuft im Netz entgegengesetzt
      if ((a + 1) % n == b) h.stale = true;                                        // Gegenseite bereits belegt
    }
    if (id[0] >= 0 && id[0] == id[1] && id[1] == id[2]) hs[id[0]].dupTri = true;
  }
  hid = {};
  pos = {};
  for (auto& h : hs) {
    std::sort(h.chords.begin(), h.chords.end());
    for (uint8_t x : h.have) if (x != 1) h.stale = true;
  }
  size_t step = std::max<size_t>(16, (size_t)threadCount() * 8);
  int done = 0;
  for (size_t s = 0; s < hs.size(); s += step) {
    report(p, p0 + (p1 - p0) * s / hs.size(), "Löcher werden geschlossen");
    size_t e = std::min(hs.size(), s + step);
    parallelFor(e - s, 1, [&](size_t i) { if (!hs[s + i].stale) buildPatch(m, hs[s + i], mode); });
    for (size_t i = s; i < e; i++) {
      Hole& h = hs[i];
      if (h.stale || h.patch.F.empty()) continue;
      int n = (int)h.L.size(), base = (int)m.V.size() - n;
      Mesh& q = h.patch;
      bool hasN = m.N.size() == m.V.size() && !m.N.empty(), hasC = m.C.size() == m.V.size() && !m.C.empty();
      for (size_t v = n; v < q.V.size(); v++) {
        m.V.push_back(q.V[v]);
        if (hasN) m.N.push_back(Vec3f(0, 0, 1));
        if (hasC) m.C.push_back(q.C[v]);
      }
      if (hasUV) {
        // Einsatz bekommt je Dreieck die Texturfarbe des nächsten Randpunkts
        PointIndex idx(std::vector<Vec3f>(q.V.begin(), q.V.begin() + n));
        for (auto& t : q.F) {
          Vec2f u = h.uv[std::max(0, idx.nearest((q.V[t[0]] + q.V[t[1]] + q.V[t[2]]) / 3))];
          for (int k = 0; k < 3; k++) m.UV.push_back(u);
        }
      }
      bool hasT = !m.tag.empty();
      for (auto& t : q.F) {
        Vec3i g;
        for (int k = 0; k < 3; k++) g[k] = t[k] < n ? h.L[t[k]] : base + t[k];
        m.F.push_back(g);
        if (hasT) m.tag.push_back(-1);
      }
      h.patch = {};
      done++;
    }
  }
  return done;
}

// Schleifen, die einen Punkt mehrfach berühren, in einfache Schleifen zerlegen; Richtung für neue Dreiecke umkehren
void addSimpleLoops(const std::vector<int>& loop, std::vector<Hole>& out, std::vector<int>& at) {
  std::vector<int> st;
  auto emit = [&](std::vector<int> L) {
    if (L.size() < 3) return;
    std::reverse(L.begin(), L.end());
    out.emplace_back();
    out.back().L = std::move(L);
  };
  for (int v : loop) {
    if (at[v] >= 0) {
      size_t k = (size_t)at[v];
      std::vector<int> sub(st.begin() + (ptrdiff_t)k, st.end());
      for (size_t i = k + 1; i < st.size(); i++) at[st[i]] = -1;
      st.resize(k + 1);
      emit(std::move(sub));
    } else {
      at[v] = (int)st.size();
      st.push_back(v);
    }
  }
  for (int v : st) at[v] = -1;
  emit(std::move(st));
}

int fillAll(Mesh& m, std::vector<Hole> hs, HoleFill mode, const Progress& p) {
  int total = 0;
  size_t all = std::max<size_t>(hs.size(), 1), seen = 0;
  while (!hs.empty()) {
    std::vector<uint8_t> used(m.V.size(), 0);
    std::vector<Hole> now, later;
    for (auto& h : hs) {
      bool clash = false;
      for (int v : h.L) clash |= used[v];
      if (!clash) for (int v : h.L) used[v] = 1;
      (clash ? later : now).push_back(std::move(h));
    }
    float p0 = (float)seen / all;
    seen += now.size();
    total += fillBatch(m, now, mode, p, p0, (float)seen / all);
    hs.swap(later);
  }
  return total;
}

}  // namespace

std::vector<HoleInfo> findHoles(const Mesh& m) {
  std::vector<HoleInfo> r;
  if (m.empty()) return r;
  auto adj = adjacency(m.F, m.V.size());
  for (auto& L : traceBoundary(m.F, adj)) {
    if (L.size() < 3) continue;
    HoleInfo h;
    h.perimeter = 0;
    BBox b;
    Vec3f c = Vec3f::Zero(), nn = c;
    const Vec3f o = m.V[L[0]];
    for (size_t i = 0; i < L.size(); i++) {
      const Vec3f &a = m.V[L[i]], &q = m.V[L[(i + 1) % L.size()]];
      float l = (q - a).norm();
      h.perimeter += l;
      c += l * (0.5f * (a + q) - o);
      nn -= (a - o).cross(q - o);  // Randkanten laufen entgegen der Füllrichtung
      b.add(a);
    }
    h.center = h.perimeter > 0 ? Vec3f(o + c / h.perimeter) : o;
    h.normal = nn.norm() > 0 ? Vec3f(nn.normalized()) : Vec3f(0, 0, 1);
    float r2 = 0;
    for (int v : L) r2 = std::max(r2, (m.V[v] - h.center).squaredNorm());
    h.diameter = std::min(2 * std::sqrt(r2), b.diag());
    h.loop = std::move(L);
    r.push_back(std::move(h));
  }
  std::stable_sort(r.begin(), r.end(), [](const HoleInfo& a, const HoleInfo& b) { return a.perimeter > b.perimeter; });
  return r;
}

void fillHole(Mesh& m, const HoleInfo& h, HoleFill mode) {
  if (h.loop.size() < 3) throw Error("Das Loch hat zu wenige Randpunkte.");
  for (int v : h.loop) if (v < 0 || (size_t)v >= m.V.size()) throw Error("Das ausgewählte Loch ist nicht mehr vorhanden.");
  std::vector<int> at(m.V.size(), -1);
  std::vector<Hole> hs;
  addSimpleLoops(h.loop, hs, at);
  if (!fillAll(m, std::move(hs), mode, {})) throw Error("Das ausgewählte Loch ist nicht mehr vorhanden oder lässt sich nicht schließen.");
  if (!m.N.empty()) computeNormals(m);
}

int fillHoles(Mesh& m, float maxPerimeter, HoleFill mode, const Progress& p) {
  if (m.empty()) return 0;
  report(p, 0, "Löcher werden gesucht");
  size_t bad = 0;
  dropInvalid(m);
  auto adj = adjacency(m.F, m.V.size(), &bad);
  if (bad) { repairMesh(m); adj = adjacency(m.F, m.V.size()); }
  else splitFans(m, adj);
  std::vector<Hole> hs;
  std::vector<int> at(m.V.size(), -1);
  for (auto& L : traceBoundary(m.F, adj)) {
    double len = 0;
    for (size_t i = 0; i < L.size(); i++) len += (m.V[L[i]] - m.V[L[(i + 1) % L.size()]]).norm();
    if (L.size() >= 3 && (maxPerimeter <= 0 || len <= maxPerimeter)) addSimpleLoops(L, hs, at);
  }
  int n = fillAll(m, std::move(hs), mode, p);
  if (n && !m.N.empty()) computeNormals(m);
  report(p, 1, "Löcher geschlossen");
  return n;
}

}  // namespace scany
