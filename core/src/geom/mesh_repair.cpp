// Reparatur: garantiert eine orientierte 2-Mannigfaltigkeit (evtl. mit Rand).
#include <cmath>
#include "geom/mesh_ops.h"
#include "geom/topology.h"
#include "geom/tri_topo.h"

namespace scany {
namespace topo {

void splitFans(Mesh& m, const std::vector<int>& adj) {
  size_t nH = m.F.size() * 3, nV = m.V.size();
  bool hasN = m.N.size() == nV, hasC = m.C.size() == nV;
  std::vector<uint8_t> seen(nH, 0), used(nV, 0);
  for (size_t s = 0; s < nH; s++) {
    if (seen[s]) continue;
    int v = m.F[s / 3][s % 3], h = (int)s;
    // im Uhrzeigersinn bis zum Rand, danach den ganzen Fächer markieren
    while (adj[h] >= 0) { h = nxt(adj[h]); if (h == (int)s) break; }
    int target = v;
    if (used[v]) {
      target = (int)m.V.size();
      m.V.push_back(Vec3f(m.V[v]));
      if (hasN) m.N.push_back(Vec3f(m.N[v]));
      if (hasC) m.C.push_back(Rgba(m.C[v]));
    } else used[v] = 1;
    int e = h;
    do {
      seen[h] = 1;
      m.F[h / 3][h % 3] = target;
      h = adj[prv(h)];
    } while (h >= 0 && h != e);
  }
}

}  // namespace topo
using namespace topo;
namespace {

void removeDuplicateFaces(Mesh& m) {
  struct T { int a, b, c, f; };
  size_t nF = m.F.size();
  std::vector<uint32_t> off(m.V.size() + 1, 0);
  for (auto& t : m.F) off[t.minCoeff() + 1]++;
  for (size_t v = 0; v < m.V.size(); v++) off[v + 1] += off[v];
  std::vector<T> e(nF);
  std::vector<uint32_t> pos(off.begin(), off.end() - 1);
  for (size_t f = 0; f < nF; f++) {
    int a = m.F[f][0], b = m.F[f][1], c = m.F[f][2];
    if (a > b) std::swap(a, b);
    if (b > c) std::swap(b, c);
    if (a > b) std::swap(a, b);
    e[pos[a]++] = {a, b, c, (int)f};
  }
  std::vector<uint8_t> del(nF, 0);
  std::vector<uint8_t> anyV(m.V.size(), 0);
  parallelFor(m.V.size(), 4096, [&](size_t v) {
    if (off[v + 1] - off[v] < 2) return;
    auto s = e.begin() + off[v], t = e.begin() + off[v + 1];
    std::sort(s, t, [](const T& x, const T& y) { return x.b != y.b ? x.b < y.b : x.c != y.c ? x.c < y.c : x.f < y.f; });
    for (auto i = s + 1; i < t; ++i)
      if (i->b == (i - 1)->b && i->c == (i - 1)->c) { del[i->f] = 1; anyV[v] = 1; }
  });
  if (std::find(anyV.begin(), anyV.end(), 1) != anyV.end()) removeFaces(m, del);
}

// Kanten der Länge 0 zusammenziehen (typisch nach Import), danach entartete Dreiecke entfernen
void mergeZeroEdges(Mesh& m) {
  UnionFind uf(m.V.size());
  bool any = false;
  for (auto& t : m.F)
    for (int i = 0; i < 3; i++) {
      int a = t[i], b = t[(i + 1) % 3];
      if (m.V[a] == m.V[b]) any |= uf.unite(a, b);
    }
  if (!any) return;
  for (auto& t : m.F) for (int i = 0; i < 3; i++) t[i] = uf.find(t[i]);
  dropInvalid(m);
}

struct Pairing {
  std::vector<int> adj;        // ungerichtet, -1 = getrennt/Rand
  std::vector<uint8_t> flip;   // Dreieck muss gedreht werden
};

// Breitensuche: Orientierung angleichen, widersprüchliche Kanten auftrennen. Mehrheit (Fläche) bestimmt die Richtung.
void orient(const Mesh& m, Pairing& P) {
  size_t nF = m.F.size();
  std::vector<int8_t> st(nF, -1);
  std::vector<int> q;
  auto dirSame = [&](int h, int g) { return from(m.F, h) == from(m.F, g); };
  for (size_t s = 0; s < nF; s++) {
    if (st[s] >= 0) continue;
    q.clear();
    q.push_back((int)s);
    st[s] = 0;
    double w[2] = {0, 0};
    for (size_t k = 0; k < q.size(); k++) {
      int f = q[k];
      auto& t = m.F[f];
      w[(int)st[f] ^ P.flip[f]] += (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]).norm();
      for (int i = 0; i < 3; i++) {
        int h = 3 * f + i, g = P.adj[h];
        if (g < 0) continue;
        int8_t want = (int8_t)(st[f] ^ (dirSame(h, g) ? 1 : 0));
        if (st[g / 3] < 0) { st[g / 3] = want; q.push_back(g / 3); }
        else if (st[g / 3] != want) P.adj[h] = P.adj[g] = -1;
      }
    }
    // w[0]: Fläche, die bereits so liegt wie bisher; Minderheit wird gedreht
    if (w[1] > w[0]) for (int f : q) st[f] ^= 1;
  }
  for (size_t f = 0; f < nF; f++) P.flip[f] = (uint8_t)st[f];
}

// Kanten mit mehr als zwei Dreiecken: nach Winkel sortieren und Körper-weise paaren
void pairFan(const Mesh& m, Pairing& P, int a, int b, const EdgeBuckets::E* e, int n) {
  Vec3f d = (m.V[b] - m.V[a]).normalized();
  Vec3f u = std::fabs(d.x()) < 0.6f ? Vec3f(1, 0, 0) : Vec3f(0, 1, 0);
  u = (u - d * d.dot(u)).normalized();
  Vec3f v = d.cross(u);
  struct S { float ang; int h; bool plus; };
  std::vector<S> s(n);
  for (int i = 0; i < n; i++) {
    int h = e[i].h;
    Vec3f w = m.V[m.F[h / 3][(h + 2) % 3]] - m.V[a];
    s[i] = {std::atan2(w.dot(v), w.dot(u)), h, (from(m.F, h) == a) != (P.flip[h / 3] != 0)};
  }
  std::sort(s.begin(), s.end(), [](const S& x, const S& y) { return x.ang != y.ang ? x.ang < y.ang : x.h < y.h; });
  // Material liegt zwischen einem '-'-Dreieck und dem im Winkel folgenden '+'-Dreieck
  std::vector<uint8_t> used(n, 0);
  int pairs = 0;
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    if (!used[i] && !used[j] && i != j && !s[i].plus && s[j].plus) {
      P.adj[s[i].h] = s[j].h;
      P.adj[s[j].h] = s[i].h;
      used[i] = used[j] = 1;
      pairs++;
    }
  }
  if (pairs) return;
  // keine passende Orientierung: das glatteste Paar verbinden
  float best = 2;
  int bi = -1, bj = -1;
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++) {
      float c = std::cos(s[i].ang - s[j].ang);  // -1 = eben fortgesetzt
      if (c < best) { best = c; bi = i; bj = j; }
    }
  if (bi >= 0) { P.adj[s[bi].h] = s[bj].h; P.adj[s[bj].h] = s[bi].h; }
}

double solidAngle(const Vec3d& a, const Vec3d& b, const Vec3d& c) {
  double la = a.norm(), lb = b.norm(), lc = c.norm();
  return 2 * std::atan2(a.dot(b.cross(c)), la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb);
}

// Geschlossene Komponenten nach außen orientieren; Hohlräume innerhalb eines Körpers bleiben nach innen gerichtet.
void orientOutward(Mesh& m) {
  int n = 0;
  auto id = faceComponents(m, &n);
  auto adj = adjacency(m.F, m.V.size());
  std::vector<uint8_t> open(n, 0), flip(n, 0);
  std::vector<double> vol(n, 0);
  std::vector<size_t> cnt(n, 0);
  std::vector<int> first(n, -1);
  std::vector<BBox> box(n);
  for (size_t f = 0; f < m.F.size(); f++) {
    int c = id[f];
    auto& t = m.F[f];
    if (first[c] < 0) first[c] = t[0];
    Vec3d o = m.V[first[c]].cast<double>();
    vol[c] += (m.V[t[0]].cast<double>() - o).dot((m.V[t[1]].cast<double>() - o).cross(m.V[t[2]].cast<double>() - o));
    cnt[c]++;
    for (int i = 0; i < 3; i++) { box[c].add(m.V[t[i]]); if (adj[3 * f + i] < 0) open[c] = 1; }
  }
  std::vector<int> neg;
  for (int c = 0; c < n; c++) if (!open[c] && vol[c] < 0) { flip[c] = 1; neg.push_back(c); }
  if (neg.empty()) return;
  std::sort(neg.begin(), neg.end(), [&](int a, int b) { return cnt[a] > cnt[b]; });
  if (neg.size() > 64) neg.resize(64);
  for (int c : neg) {
    const Vec3f& q = m.V[first[c]];
    std::vector<uint8_t> in(n, 0);
    bool any = false;
    for (int k = 0; k < n; k++)
      if (k != c && !open[k] && vol[k] > 0 && (q.array() >= box[k].lo.array()).all() && (q.array() <= box[k].hi.array()).all()) in[k] = 1, any = true;
    if (!any) continue;
    double w = 0;
    Vec3d o = q.cast<double>();
    for (size_t f = 0; f < m.F.size(); f++)
      if (in[id[f]]) w += solidAngle(m.V[m.F[f][0]].cast<double>() - o, m.V[m.F[f][1]].cast<double>() - o, m.V[m.F[f][2]].cast<double>() - o);
    if (w / (4 * M_PI) > 0.5) flip[c] = 0;
  }
  for (size_t f = 0; f < m.F.size(); f++) if (flip[id[f]]) flipFace(m, (int)f);
}

}  // namespace

void repairMesh(Mesh& m, const Progress& p) {
  report(p, 0, "Netz wird geprüft");
  bool hadN = !m.N.empty();
  dropInvalid(m);
  mergeZeroEdges(m);
  removeDuplicateFaces(m);
  if (m.F.empty()) { compact(m); return; }
  for (int round = 0;; round++) {
    report(p, std::min(0.15f + 0.2f * round, 0.75f), "Netz wird repariert");
    Pairing P;
    P.adj.assign(m.F.size() * 3, -1);
    P.flip.assign(m.F.size(), 0);
    auto b = edgeBuckets(m.F, m.V.size());
    bool complex = false;
    forEachEdge(b, [&](int, int, const EdgeBuckets::E* e, int n) {
      if (n == 2) { P.adj[e[0].h] = e[1].h; P.adj[e[1].h] = e[0].h; }
      else if (n > 2) complex = true;
    });
    orient(m, P);
    if (complex) {
      forEachEdge(b, [&](int a, int c, const EdgeBuckets::E* e, int n) { if (n > 2) pairFan(m, P, a, c, e, n); });
      orient(m, P);
    }
    b = {};
    // Drehen: Halbkante i eines gedrehten Dreiecks wird zu 2-i
    auto mp = [&](int h) { return h < 0 ? h : P.flip[h / 3] ? 3 * (h / 3) + 2 - h % 3 : h; };
    std::vector<int> adj(P.adj.size());
    for (size_t h = 0; h < adj.size(); h++) adj[mp((int)h)] = mp(P.adj[h]);
    for (size_t f = 0; f < m.F.size(); f++) if (P.flip[f]) flipFace(m, (int)f);
    P = {};
    splitFans(m, adj);
    // Rest: Kanten, die trotz Auftrennen über dieselben Punkte laufen -> überzählige Dreiecke löschen
    size_t bad = 0;
    adj = adjacency(m.F, m.V.size(), &bad);
    if (!bad) break;
    std::vector<uint8_t> del(m.F.size(), 0);
    auto area = [&](int h) { auto& t = m.F[h / 3]; return (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]).norm(); };
    b = edgeBuckets(m.F, m.V.size());
    forEachEdge(b, [&](int a, int, const EdgeBuckets::E* e, int n) {
      if (adj[e[0].h] != -2) return;
      int keep[2] = {-1, -1};  // je Richtung das größte Dreieck
      for (int i = 0; i < n; i++) {
        int k = from(m.F, e[i].h) == a;
        if (keep[k] < 0 || area(e[i].h) > area(keep[k])) keep[k] = e[i].h;
      }
      for (int i = 0; i < n; i++) if (e[i].h != keep[0] && e[i].h != keep[1]) del[e[i].h / 3] = 1;
    });
    removeFaces(m, del);
    if (m.F.empty()) break;
  }
  report(p, 0.85f, "Netz wird ausgerichtet");
  orientOutward(m);
  compact(m);
  if (hadN) computeNormals(m);
  report(p, 1, "Netz repariert");
}

namespace topo {

TriTopo::TriTopo(Mesh& mesh) : m(mesh) {
  dropInvalid(m);
  size_t bad = 0;
  O = adjacency(m.F, m.V.size(), &bad);
  // deckungsgleiche Dreiecke teilen sich alle drei Kanten
  for (size_t f = 0; f < m.F.size() && !bad; f++)
    bad = O[3 * f] >= 0 && O[3 * f + 1] >= 0 && O[3 * f] / 3 == O[3 * f + 1] / 3;
  if (bad) {
    repairMesh(m);
    O = adjacency(m.F, m.V.size(), &bad);
  } else splitFans(m, O);
  VH.assign(m.V.size(), -1);
  for (size_t h = 0; h < O.size(); h++) {
    int v = m.F[h / 3][h % 3];
    if (VH[v] < 0 || O[h] < 0) VH[v] = (int)h;
  }
  dead.assign(m.F.size(), 0);
  live = m.F.size();
  mark_.assign(m.V.size(), 0);
}

bool TriTopo::linkOk(int h) {
  int a = from(h), b = to(h), g = O[h];
  if (a == b) return false;
  if (g >= 0 && boundary(a) && boundary(b)) return false;
  if (g < 0 && O[nxt(h)] < 0 && O[prv(h)] < 0) return false;
  if (mark_.size() < m.V.size()) mark_.resize(m.V.size() + m.V.size() / 2, 0);
  if (++stamp_ == 0) { std::fill(mark_.begin(), mark_.end(), 0); stamp_ = 1; }
  int common = 0, va = 0, vb = 0;
  neighbors(a, [&](int v) { mark_[v] = stamp_; va++; });
  neighbors(b, [&](int v) { common += mark_[v] == stamp_; vb++; });
  if (common != (g >= 0 ? 2 : 1)) return false;
  if (va <= 3 && vb <= 3 && !boundary(a) && !boundary(b)) return false;  // Tetraeder
  return true;
}

void TriTopo::collapse(int h) {
  int a = from(h), b = to(h), g = O[h], c = apex(h), d = g >= 0 ? apex(g) : -1;
  int n = O[nxt(h)], p = O[prv(h)];
  int gn = g >= 0 ? O[nxt(g)] : -1, gp = g >= 0 ? O[prv(g)] : -1;
  int s = VH[a], k = s;
  do { m.F[k / 3][k % 3] = b; k = O[prv(k)]; } while (k >= 0 && k != s);
  link(n, p);
  dead[h / 3] = 1;
  live--;
  if (g >= 0) {
    link(gn, gp);
    dead[g / 3] = 1;
    live--;
  }
  VH[a] = -1;
  fix(c, n >= 0 ? n : nxt(p));
  if (g >= 0) fix(d, gn >= 0 ? gn : nxt(gp));
  fix(b, p >= 0 ? p : nxt(n));
}

void TriTopo::flip(int h) {
  int g = O[h], f0 = h / 3, f1 = g / 3;
  int a = from(h), b = to(h), c = apex(h), d = apex(g);
  int n = O[nxt(h)], p = O[prv(h)], gn = O[nxt(g)], gp = O[prv(g)];
  m.F[f0] = Vec3i(a, d, c);
  m.F[f1] = Vec3i(d, b, c);
  auto set = [&](int x, int y) { O[x] = y; if (y >= 0) O[y] = x; };
  set(3 * f0, gn);
  set(3 * f0 + 1, 3 * f1 + 2);
  set(3 * f0 + 2, p);
  set(3 * f1, gp);
  set(3 * f1 + 1, n);
  fix(a, 3 * f0);
  fix(b, 3 * f1 + 1);
  fix(c, 3 * f0 + 2);
  fix(d, 3 * f1);
}

int TriTopo::split(int h, const Vec3f& pos) {
  int g = O[h], f0 = h / 3, a = from(h), b = to(h), c = apex(h);
  int n = O[nxt(h)], p = O[prv(h)];
  int v = (int)m.V.size();
  m.V.push_back(pos);
  VH.push_back(-1);
  if (!m.C.empty()) {
    Rgba x = m.C[a], y = m.C[b], r;
    for (int i = 0; i < 4; i++) r[i] = (uint8_t)((x[i] + y[i] + 1) / 2);
    m.C.push_back(r);
  }
  auto addFace = [&](int src) {
    m.F.push_back(Vec3i(0, 0, 0));
    O.resize(O.size() + 3, -1);
    dead.push_back(0);
    if (!m.tag.empty()) m.tag.push_back(int(m.tag[src]));
    live++;
    return (int)m.F.size() - 1;
  };
  auto set = [&](int x, int y) { O[x] = y; if (y >= 0) O[y] = x; };
  int f2 = addFace(f0);
  m.F[f0] = Vec3i(a, v, c);
  m.F[f2] = Vec3i(v, b, c);
  if (g < 0) {
    O[3 * f0] = O[3 * f2] = -1;
  } else {
    int f1 = g / 3, d = apex(g), gn = O[nxt(g)], gp = O[prv(g)];
    int f3 = addFace(f1);
    m.F[f1] = Vec3i(b, v, d);
    m.F[f3] = Vec3i(v, a, d);
    set(3 * f1 + 2, gp);
    set(3 * f3 + 1, gn);
    set(3 * f1 + 1, 3 * f3 + 2);
    set(3 * f0, 3 * f3);
    set(3 * f2, 3 * f1);
    fix(d, 3 * f1 + 2);
  }
  set(3 * f0 + 2, p);
  set(3 * f2 + 1, n);
  set(3 * f0 + 1, 3 * f2 + 2);
  fix(v, 3 * f2);
  fix(a, 3 * f0);
  fix(b, 3 * f2 + 1);
  fix(c, 3 * f0 + 2);
  return v;
}

void TriTopo::finish() {
  if (m.N.size() != m.V.size()) m.N.clear();
  removeFaces(m, dead);
  O.clear(); VH.clear(); dead.clear();
}

}  // namespace topo
}  // namespace scany
