// Exakte Boolesche Operationen (Manifold) mit Erhalt der Flächenzuordnung, auch für offene Netze.
#include <Eigen/Dense>
#include <algorithm>
#include <unordered_map>
#include "cad/cad_internal.h"
#include "cad/cdt.h"
#include "manifold/manifold.h"

namespace scany::cad {

size_t closeOpen(Mesh& m) {
  Topo t = buildTopo(m); size_t nf0 = m.F.size();
  std::unordered_map<int, int> nx; std::vector<int> st;
  for (size_t f = 0; f < nf0; f++) for (int k = 0; k < 3; k++) if (t.ff[f][k] < 0) { nx[m.F[f][(k + 1) % 3]] = m.F[f][k]; st.push_back(m.F[f][(k + 1) % 3]); }   // Deckelumlauf entgegengesetzt
  if (st.empty()) return 0;
  std::sort(st.begin(), st.end());
  std::vector<std::vector<int>> loops; std::set<int> seen;
  for (int s : st) { if (seen.count(s)) continue; std::vector<int> l; int v = s; while (seen.insert(v).second) { l.push_back(v); v = nx.at(v); } loops.push_back(l); }
  std::sort(loops.begin(), loops.end(), [](auto& a, auto& b) { return a.size() > b.size(); });
  auto pos = [&](int v) { return Vec3d(m.V[v].cast<double>()); };
  double h = medianEdge(m); std::vector<uint8_t> used(loops.size(), 0);
  auto addF = [&](int a, int b, int c) { m.F.push_back({a, b, c}); if (!m.tag.empty()) m.tag.push_back(-1); };
  auto fan = [&](const std::vector<int>& l) {
    if (l.size() == 3) { addF(l[0], l[1], l[2]); return; }
    Vec3d c = Vec3d::Zero(); for (int v : l) c += pos(v); c /= (double)l.size(); int id = (int)m.V.size(); m.V.push_back(c.cast<float>()); if (!m.C.empty()) m.C.push_back(m.C[l[0]]); if (!m.N.empty()) m.N.push_back(m.N[l[0]]);
    for (size_t i = 0; i < l.size(); i++) addF(l[i], l[(i + 1) % l.size()], id); };
  for (size_t i = 0; i < loops.size(); i++) {
    if (used[i]) continue;
    FitPts q; Vec3d ar = Vec3d::Zero(); for (size_t k = 0; k < loops[i].size(); k++) { q.x.push_back(pos(loops[i][k])); q.n.push_back(Vec3d::Zero()); q.w.push_back(1); ar += (pos(loops[i][k]) - pos(loops[i][0])).cross(pos(loops[i][(k + 1) % loops[i].size()]) - pos(loops[i][0])); }
    Surf s; q.n[0] = ar; double r = 0; std::vector<size_t> grp{i};
    bool pl = loops[i].size() > 3 && ar.norm() > 1e-9 && fitPlane(q, s, &r) && r < 1.5 * h;
    if (pl) for (size_t j = i + 1; j < loops.size(); j++) if (!used[j]) { double mx = 0; for (int v : loops[j]) mx = std::max(mx, std::fabs(s.dist(pos(v)))); if (mx < 3 * h) grp.push_back(j); }
    bool ok = false;
    if (pl) for (int pass = 0; pass < 2 && !ok; pass++) {
      if (pass) grp.resize(1);
      try {
        Vec3d e1, e2; frameOf(s.n, e1, e2); std::vector<Eigen::Vector2d> P; std::vector<int> gid; std::vector<std::pair<int, int>> cs;
        for (size_t j : grp) { int b = (int)P.size(), n = (int)loops[j].size(); for (int k = 0; k < n; k++) { Vec3d d = pos(loops[j][k]) - s.p; P.push_back({d.dot(e1), d.dot(e2)}); gid.push_back(loops[j][k]); cs.push_back({b + k, b + (k + 1) % n}); } }
        Cdt D(P); for (auto& c : cs) D.constrain(c.first, c.second);
        auto tr = D.inside(); std::set<int> cov; for (auto& a : tr) for (int k = 0; k < 3; k++) cov.insert(a[k]);
        if (cov.size() == P.size()) { for (auto& a : tr) addF(gid[a[0]], gid[a[1]], gid[a[2]]); for (size_t j : grp) used[j] = 1; ok = true; }
      } catch (TopoError&) {}
    }
    if (!ok) { fan(loops[i]); used[i] = 1; }
  }
  return m.F.size() - nf0;
}

static manifold::Manifold toManifold(const Mesh& m, uint32_t id) {
  manifold::MeshGL64 g; g.numProp = 3; g.vertProperties.reserve(m.V.size() * 3); g.triVerts.reserve(m.F.size() * 3);
  for (auto& v : m.V) for (int k = 0; k < 3; k++) g.vertProperties.push_back(v[k]);
  for (size_t i = 0; i < m.F.size(); i++) { for (int k = 0; k < 3; k++) g.triVerts.push_back((uint32_t)m.F[i][k]); g.faceID.push_back((uint32_t)i); }
  g.runIndex = {0, (uint32_t)g.triVerts.size()}; g.runOriginalID = {id};
  return manifold::Manifold(g);
}

Mesh booleanTool(const Mesh& in, const Mesh& tool, bool add) {
  Mesh m = in; m.N.clear(); size_t nf0 = m.F.size(); closeOpen(m);
  uint32_t id = manifold::Manifold::ReserveIDs(2);
  manifold::Manifold A = toManifold(m, id), B = toManifold(tool, id + 1);
  if (A.Status() != manifold::Manifold::Error::NoError) throw Error("Das Netz ist für diese Änderung nicht sauber genug. Bitte zuerst „Netz reparieren“ ausführen.");
  if (B.Status() != manifold::Manifold::Error::NoError) throw Error("Die neue Geometrie ist ungültig. Bitte Maße prüfen.");
  if (A.Volume() < 0) throw Error("Die Oberfläche ist nach innen gerichtet. Bitte zuerst „Netz reparieren“ ausführen.");
  manifold::Manifold R = add ? A + B : A - B;
  if (R.Status() != manifold::Manifold::Error::NoError || R.IsEmpty()) throw Error("Die Änderung lässt kein gültiges Teil übrig. Bitte Maße und Position prüfen.");
  auto g = R.GetMeshGL64();
  Mesh out; std::vector<int> id2(g.NumVert());
  for (size_t i = 0; i < id2.size(); i++) id2[i] = (int)i;
  for (size_t i = 0; i < g.mergeFromVert.size(); i++) id2[g.mergeFromVert[i]] = (int)g.mergeToVert[i];
  for (size_t i = 0; i < id2.size(); i++) { int v = (int)i; while (id2[v] != v) v = id2[v]; id2[i] = v; }
  std::vector<int> nid(g.NumVert(), -1);
  for (size_t r = 0; r + 1 < g.runIndex.size(); r++) {
    bool tl = g.runOriginalID[r] == id + 1;
    for (size_t t = g.runIndex[r] / 3; t < g.runIndex[r + 1] / 3; t++) {
      size_t src = g.faceID.empty() ? 0 : g.faceID[t];
      if (!tl && src >= nf0) continue;       // vorübergehender Deckel
      Vec3i f; for (int k = 0; k < 3; k++) { int v = id2[g.triVerts[3 * t + k]]; if (nid[v] < 0) { nid[v] = (int)out.V.size(); auto p = g.GetVertPos(v); out.V.push_back(Vec3f((float)p.x, (float)p.y, (float)p.z)); } f[k] = nid[v]; }
      out.F.push_back(f); out.tag.push_back(tl ? (tool.tag.empty() ? -1 : tool.tag[src]) : (in.tag.empty() ? -1 : in.tag[src]));
    }
  }
  if (out.F.empty()) throw Error("Die Änderung lässt kein gültiges Teil übrig. Bitte Maße und Position prüfen.");
  if (!in.C.empty()) transferColors(in, out);
  return out;
}
}  // namespace scany::cad
