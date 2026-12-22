// Ebener Schnitt mit exakt auf der Ebene liegenden Schnittpunkten und optionalem Deckel.
#include <cmath>
#include "geom/mesh_ops.h"
#include "geom/topology.h"
#include "manifold/polygon.h"

namespace scany {
using namespace topo;
namespace topo {

// Alles mit s < 0 abschneiden; neue Punkte auf s = 0. 'on' markiert Punkte auf der Schnittkurve und wird mitgeführt.
// plane: Normale der Schnittebene (für Flächen, die ganz in der Ebene liegen), sonst nullptr.
void clipField(Mesh& m, const std::vector<float>& s, std::vector<uint8_t>& on, const Vec3d* plane,
               const std::function<Vec3f(const Vec3f&)>& project) {
  size_t nV = m.V.size(), nF = m.F.size();
  bool hasC = m.C.size() == nV && nV, hasUV = m.UV.size() == nF * 3 && nF, hasT = m.tag.size() == nF && nF;
  // Schnittpunkte je Kante einmal erzeugen
  std::vector<int> cutV(nF * 3, -1);
  {
    auto b = edgeBuckets(m.F, nV);
    forEachEdge(b, [&](int a, int c, const EdgeBuckets::E* e, int k) {
      if (!((s[a] < 0 && s[c] > 0) || (s[a] > 0 && s[c] < 0))) return;
      float t = s[a] / (s[a] - s[c]);
      int id = (int)m.V.size();
      Vec3f p = m.V[a] + t * (m.V[c] - m.V[a]);
      if (project) p = project(p);
      m.V.push_back(p);
      on.push_back(1);
      if (hasC) {
        Rgba r;
        for (int i = 0; i < 4; i++) r[i] = (uint8_t)std::lround(m.C[a][i] * (1 - t) + m.C[c][i] * t);
        m.C.push_back(r);
      }
      for (int i = 0; i < k; i++) cutV[e[i].h] = id;
    });
  }
  std::vector<Vec3i> F;
  std::vector<Vec2f> UV;
  std::vector<int> tag;
  F.reserve(nF);
  for (size_t f = 0; f < nF; f++) {
    Vec3i t = m.F[f];
    int neg = 0, posi = 0;
    for (int i = 0; i < 3; i++) { neg += s[t[i]] < 0; posi += s[t[i]] > 0; }
    auto emit = [&](const Vec3i& q, const Vec2f* uv) {
      F.push_back(q);
      if (hasUV) for (int i = 0; i < 3; i++) UV.push_back(uv[i]);
      if (hasT) tag.push_back(m.tag[f]);
    };
    const Vec2f* uvf = hasUV ? &m.UV[3 * f] : nullptr;
    if (!posi) {
      // in der Ebene liegende Fläche behalten, wenn sie Begrenzung des verbleibenden Teils ist (Normale nach -n)
      if (!neg && (!plane || faceNormal(m, (int)f).cast<double>().dot(*plane) < 0)) emit(t, uvf);
      continue;
    }
    if (!neg) { emit(t, uvf); continue; }
    // Polygon beschneiden (Reihenfolge und damit Orientierung bleibt)
    int poly[4], k = 0;
    Vec2f puv[4];
    for (int i = 0; i < 3; i++) {
      int j = (i + 1) % 3;
      if (s[t[i]] >= 0) { if (hasUV) puv[k] = uvf[i]; poly[k++] = t[i]; }
      if (cutV[3 * f + i] >= 0) {
        float a = s[t[i]] / (s[t[i]] - s[t[j]]);
        if (hasUV) puv[k] = uvf[i] + a * (uvf[j] - uvf[i]);
        poly[k++] = cutV[3 * f + i];
      }
    }
    // Viereck über die kürzere Diagonale teilen
    int r = k == 4 && (m.V[poly[1]] - m.V[poly[3]]).squaredNorm() < (m.V[poly[0]] - m.V[poly[2]]).squaredNorm() ? 1 : 0;
    for (int i = 1; i + 1 < k; i++) {
      int x = r, y = (r + i) % k, z = (r + i + 1) % k;
      Vec2f q[3] = {puv[x], puv[y], puv[z]};
      emit(Vec3i(poly[x], poly[y], poly[z]), q);
    }
  }
  m.F.swap(F);
  if (hasUV) m.UV.swap(UV); else m.UV.clear();
  if (hasT) m.tag.swap(tag);
  m.N.clear();
  // unbenutzte Punkte entfernen, 'on' mitführen
  {
    std::vector<uint8_t> used(m.V.size(), 0);
    for (auto& t : m.F) for (int i = 0; i < 3; i++) used[t[i]] = 1;
    size_t k = 0;
    for (size_t v = 0; v < used.size(); v++) if (used[v]) on[k++] = on[v];
    on.resize(k);
    compact(m);
  }
}

}  // namespace topo
namespace {

void capPlane(Mesh& m, const Vec3f& n, const std::vector<uint8_t>& onIn) {
  // Fliegen-Punkte trennen, damit die Schnittkurven eindeutig sind
  size_t bad = 0;
  auto adj = adjacency(m.F, m.V.size(), &bad);
  std::vector<uint8_t> on(onIn);
  if (bad) {
    // nicht mannigfaltig: reparieren und Zugehörigkeit zur Ebene über die Position neu bestimmen
    std::vector<Vec3f> pts;
    for (size_t v = 0; v < m.V.size(); v++) if (on[v]) pts.push_back(m.V[v]);
    repairMesh(m);
    PointIndex idx(pts);
    on.assign(m.V.size(), 0);
    parallelFor(m.V.size(), 1024, [&](size_t v) { float d2; on[v] = idx.nearest(m.V[v], &d2) >= 0 && d2 == 0; });
    adj = adjacency(m.F, m.V.size());
  } else {
    size_t old = m.V.size();
    splitFans(m, adj);
    if (m.V.size() != old) {
      std::vector<uint8_t> q(m.V.size(), 0);
      std::copy(on.begin(), on.end(), q.begin());
      // abgespaltene Punkte liegen an derselben Stelle: über die Ebene (0-Abstand der Kopie) markieren
      std::vector<Vec3f> pts;
      for (size_t v = 0; v < old; v++) if (on[v]) pts.push_back(m.V[v]);
      PointIndex idx(pts);
      for (size_t v = old; v < m.V.size(); v++) { float d2; q[v] = idx.nearest(m.V[v], &d2) >= 0 && d2 == 0; }
      on.swap(q);
    }
  }
  // Rand-Halbkanten auf der Ebene; Deckel läuft entgegengesetzt: next[b] = a
  std::vector<int> next(m.V.size(), -1), prevCnt(m.V.size(), 0), edgeOf(m.V.size(), -1);
  size_t cnt = 0;
  for (size_t h = 0; h < adj.size(); h++) {
    if (adj[h] != -1) continue;
    int a = from(m.F, (int)h), b = to(m.F, (int)h);
    if (!on[a] || !on[b] || next[b] >= 0) continue;
    next[b] = a;
    edgeOf[b] = (int)h;
    prevCnt[a]++;
    cnt++;
  }
  if (!cnt) return;
  // Offene Ketten (Schnitt lief durch ein Loch) mit der jeweils nächstgelegenen Kette verbinden
  std::vector<int> starts, ends;
  for (size_t v = 0; v < next.size(); v++) if (next[v] >= 0 && !prevCnt[v]) starts.push_back((int)v);
  for (int s : starts) { int v = s; while (next[v] >= 0) v = next[v]; ends.push_back(v); }
  if (starts.size() <= 2000) {
    struct D { float d; int e, s; };
    std::vector<D> ds;
    for (size_t e = 0; e < ends.size(); e++) for (size_t s = 0; s < starts.size(); s++) ds.push_back({(m.V[ends[e]] - m.V[starts[s]]).norm(), (int)e, (int)s});
    std::sort(ds.begin(), ds.end(), [](const D& a, const D& b) { return a.d < b.d; });
    std::vector<uint8_t> ue(ends.size(), 0), us(starts.size(), 0);
    for (auto& d : ds) if (!ue[d.e] && !us[d.s]) { ue[d.e] = us[d.s] = 1; next[ends[d.e]] = starts[d.s]; }
  }
  // Schleifen -> 2D-Polygone, Deckelnormale zeigt nach -n
  Vec3f w = -n, u = w.unitOrthogonal(), v = w.cross(u);
  manifold::PolygonsIdx polys;
  std::vector<uint8_t> seen(m.V.size(), 0);
  Vec3f o = Vec3f::Zero();
  for (size_t s = 0; s < next.size(); s++) if (next[s] >= 0) { o = m.V[s]; break; }
  for (size_t s = 0; s < next.size(); s++) {
    if (next[s] < 0 || seen[s]) continue;
    manifold::SimplePolygonIdx poly;
    int c = (int)s;
    while (c >= 0 && !seen[c]) {
      seen[c] = 1;
      Vec3f d = m.V[c] - o;
      poly.push_back({{(double)u.dot(d), (double)v.dot(d)}, c});
      c = next[c];
    }
    if (c == (int)s && poly.size() >= 3) polys.push_back(std::move(poly));
  }
  if (polys.empty()) return;
  std::vector<manifold::ivec3> tri;
  try { tri = manifold::TriangulateIdx(polys); }
  catch (const std::exception&) { throw Error("Die Schnittfläche konnte nicht geschlossen werden."); }
  bool hasUV = !m.UV.empty(), hasT = !m.tag.empty();
  for (auto& t : tri) {
    if (t[0] == t[1] || t[1] == t[2] || t[0] == t[2]) continue;
    if (hasUV) {  // Deckel bekommt je Dreieck eine einheitliche Texturfarbe vom Rand
      int h = -1;
      for (int k = 0; k < 3 && h < 0; k++) h = edgeOf[t[k]];
      Vec2f c = h >= 0 ? m.UV[nxt(h)] : Vec2f(Vec2f::Zero());
      for (int k = 0; k < 3; k++) m.UV.push_back(c);
    }
    m.F.push_back(Vec3i(t[0], t[1], t[2]));
    if (hasT) m.tag.push_back(-1);
  }
  adjacency(m.F, m.V.size(), &bad);
  if (bad) repairMesh(m);
}

}  // namespace

void cutPlane(Mesh& m, const Vec3f& nIn, float dIn, bool cap) {
  if (m.empty()) return;
  double ln = nIn.cast<double>().norm();
  if (!(ln > 0) || !std::isfinite(ln) || !std::isfinite(dIn)) throw Error("Ungültige Schnittebene.");
  dropInvalid(m);
  if (m.empty()) return;
  Vec3d n = nIn.cast<double>() / ln;
  double d = dIn / ln;
  bool hadN = !m.N.empty();
  size_t nV = m.V.size();
  float eps = std::max(1e-6f * bboxOf(m.V).diag(), 1e-7f);
  std::vector<float> s(nV);
  std::vector<uint8_t> on(nV, 0);
  auto project = [&](const Vec3f& p) {  // exakt (im Rahmen von float) auf die Ebene legen
    Vec3d q = p.cast<double>();
    return Vec3f((q - n * (n.dot(q) + d)).cast<float>());
  };
  parallelFor(nV, 8192, [&](size_t v) {
    double x = n.dot(m.V[v].cast<double>()) + d;
    if (std::fabs(x) <= eps) { x = 0; on[v] = 1; m.V[v] = project(m.V[v]); }
    s[v] = (float)x;
  });
  clipField(m, s, on, &n, project);
  if (cap && !m.F.empty()) capPlane(m, n.cast<float>(), on);
  if (hadN) computeNormals(m);
}

}  // namespace scany
