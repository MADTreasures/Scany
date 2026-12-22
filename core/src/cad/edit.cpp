// Parametrische Änderungen. Grundprinzip: Parameter setzen, betroffene Flächen exakt neu verschneiden (rebuild);
// ändert sich die Topologie, übernimmt eine exakte Boolesche Operation. Bei Fehlern bleibt das Teil unverändert.
#include <Eigen/Dense>
#include <algorithm>
#include "base/log.h"
#include "cad/cad_internal.h"

namespace scany::cad {
namespace {
bool set(double v) { return std::isfinite(v); }
bool isCyl(const Feature& f) { return f.type == Type::Bore || f.type == Type::Shaft; }
int nextId(const Part& p) { int n = 0; for (auto& f : p.features) n = std::max(n, f.id + 1); return n; }
const Feature& need(const Part& p, int id) { const Feature* f = p.find(id); if (!f) throw Error("Das gewählte Merkmal ist nicht mehr vorhanden."); return *f; }
void checkPart(const Part& p) { if (p.mesh.empty()) throw Error("Kein Modell geladen."); if (p.mesh.tag.size() != p.mesh.F.size()) throw Error("Bitte zuerst die Geometrieerkennung ausführen."); }
void prune(Part& p) { std::set<int> live(p.mesh.tag.begin(), p.mesh.tag.end()); p.features.erase(std::remove_if(p.features.begin(), p.features.end(), [&](const Feature& f) { return isSurface(f) && !live.count(f.id); }), p.features.end()); }

void slotEdit(Part& w, const Feature& s, double length, double width, std::set<int>& ch);
/// Tangentialbeziehungen geschlossener Gruppen (Rundungen, Langlochenden) nach Änderung der Ebenen/Zylinder nachführen
void follow(Part& p, std::set<int>& ch) {
  for (auto& f : p.features) if (f.type == Type::Fillet && (ch.count(f.a) || ch.count(f.b) || ch.count(f.id))) ch.insert(f.id);
  applyFilletGeometry(p);
  // Noch nicht exakte Langlöcher an geänderten Flächen: Wände und Enden erst exakt tangential ausrichten
  std::set<int> nb = ch; for (auto& f : p.features) if (isSurface(f) && ch.count(f.id)) nb.insert(f.neighbors.begin(), f.neighbors.end());
  std::vector<Feature> sl; for (auto& f : p.features) if (f.type == Type::Slot && f.neighbors.size() == 4) sl.push_back(f);
  for (auto& s : sl) { bool hit = false, ex = true, own = false; for (int n : s.neighbors) { const Feature* g = p.find(n); hit |= nb.count(n) > 0; own |= ch.count(n) > 0; ex = ex && g && g->exact; } if (hit && !ex && !own) slotEdit(p, s, NAN, NAN, ch); }
}
/// Teilzylinder mit parallelen, tangentialen Wänden: alle zugehörigen Flächen {Wand, Zylinder, Wand, Zylinder}
std::vector<int> slotOf(const Part& p, int cyl) { for (auto& f : p.features) if (f.type == Type::Slot && std::find(f.neighbors.begin(), f.neighbors.end(), cyl) != f.neighbors.end()) return f.neighbors; return {}; }

struct Job { std::map<int, Surf> old; std::set<int> snap; std::set<std::pair<int, int>> force; std::map<int, int> relabel; std::set<int> gone; };

/// Netz passend zu den geänderten Parametern neu aufbauen
void rebuildJob(Part& w, Job j, const Progress& prog) {
  // gekrümmte Nachbarn werden immer mit umgebaut
  for (bool more = true; more;) { more = false; for (auto& f : w.features) if (isSurface(f) && f.type != Type::Plane && !j.snap.count(f.id) && !j.gone.count(f.id) && !j.relabel.count(f.id)) for (int n : f.neighbors) if (j.snap.count(n)) { j.snap.insert(f.id); more = true; break; } }
  RebuildSpec sp; Topo t = buildTopo(w.mesh); sp.h = medianEdge(w.mesh); sp.tol = w.tolerance; sp.snap = j.snap; sp.force = j.force; sp.old = j.old;
  std::set<int> only = j.snap; for (auto& f : j.force) { only.insert(f.first); only.insert(f.second); } for (auto& [a, b] : j.relabel) only.insert(a); only.insert(j.gone.begin(), j.gone.end());
  // Zerlegung mit den alten Flächenlagen bestimmen (tag), Parameter sind schon neu
  sp.lab = absorbTransitions(w.mesh, t, w.mesh.tag, transitionWidth(w.tolerance, sp.h), sp.h, j.old.empty() ? surfaces(w) : j.old, 1e9, &only);
  sp.orig = w.mesh.tag;
  if (!j.relabel.empty()) for (auto& l : sp.lab) { auto it = j.relabel.find(l); if (it != j.relabel.end()) l = it->second; }
  if (!j.gone.empty()) {
    for (auto& l : sp.lab) if (j.gone.count(l)) l = kGone;
    // abgetrennte Reste (Bohrungsgrund, Stirnfläche) ebenfalls entfernen
    std::vector<int> comp(w.mesh.F.size(), -1), st; std::vector<double> ar; std::vector<uint8_t> tch; double tot = 0;
    for (size_t i = 0; i < comp.size(); i++) if (comp[i] < 0 && sp.lab[i] != kGone) { int c = (int)ar.size(); ar.push_back(0); tch.push_back(0); st.assign(1, (int)i); comp[i] = c;
      for (size_t k = 0; k < st.size(); k++) { const Vec3i& f = w.mesh.F[st[k]]; ar[c] += (w.mesh.V[f[1]] - w.mesh.V[f[0]]).cross(w.mesh.V[f[2]] - w.mesh.V[f[0]]).norm(); for (int e = 0; e < 3; e++) { int g = t.ff[st[k]][e]; if (g < 0) continue; if (sp.lab[g] == kGone) { tch[c] = 1; continue; } if (comp[g] < 0) { comp[g] = c; st.push_back(g); } } } tot = std::max(tot, ar[c]); }
    if (ar.empty()) throw Error("Dieses Merkmal kann nicht entfernt werden – es bliebe nichts vom Teil übrig.");
    for (size_t i = 0; i < comp.size(); i++) if (comp[i] >= 0 && tch[comp[i]] && ar[comp[i]] < 0.34 * tot) sp.lab[i] = kGone;
  }
  // Änderungen dürfen keine Nachbarfläche stillschweigend unverändert lassen
  std::set<int> must = j.snap; for (auto& f : w.features) must.insert(f.id);
  rebuildPart(w, sp, must, prog);
}
void finishEdit(Part& w, const std::set<int>& exact) {
  prune(w);
  // Durch den Umbau exakt gewordene Flächen (auch mitgezogene gekrümmte Nachbarn) kennzeichnen
  Topo t = buildTopo(w.mesh); std::map<int, double> mx; auto s = surfaces(w);
  for (size_t i = 0; i < w.mesh.F.size(); i++) { auto it = s.find(w.mesh.tag[i]); if (it == s.end()) continue; double& m = mx[it->first]; for (int k = 0; k < 3; k++) m = std::max(m, std::fabs(it->second.dist(w.mesh.V[w.mesh.F[i][k]].cast<double>()))); }
  for (auto& f : w.features) if (isSurface(f)) f.exact = mx.count(f.id) && mx[f.id] < 2e-4;
  for (int id : exact) if (auto* f = w.find(id)) f->exact = true;
  updateFeatures(w, false);
}

// ---- Werkzeugkörper --------------------------------------------------------------------------
Mesh cylinderTool(const Vec3d& p, const Vec3d& ax, double r, double len, int wall, int cap0, int cap1) {
  Mesh m; Vec3d e1, e2; frameOf(ax, e1, e2); int n = circleSegments(r); 
  for (int k = 0; k < 2; k++) for (int i = 0; i < n; i++) { double a = 2 * kPi * i / n; m.V.push_back((p + ax * (k * len) + r * (std::cos(a) * e1 + std::sin(a) * e2)).cast<float>()); }
  int c0 = (int)m.V.size(); m.V.push_back(p.cast<float>()); m.V.push_back((p + ax * len).cast<float>());
  auto f = [&](int a, int b, int c, int t) { m.F.push_back({a, b, c}); m.tag.push_back(t); };
  for (int i = 0; i < n; i++) { int j = (i + 1) % n; f(i, j, n + j, wall); f(i, n + j, n + i, wall); f(c0, j, i, cap0); f(c0 + 1, n + i, n + j, cap1); }
  return m;
}
Mesh boxTool(const Vec3d& c, const Vec3d& ax, const Vec3d& u, double L, double W, double H, const int tag[6]) {   // Boden bei c; tag: +u,+v,-u,-v,unten,oben
  Mesh m; Vec3d v = ax.cross(u); const double s[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
  for (int k = 0; k < 2; k++) for (auto& q : s) m.V.push_back((c + u * (0.5 * L * q[0]) + v * (0.5 * W * q[1]) + ax * (k * H)).cast<float>());
  auto f = [&](int a, int b, int c2, int d, int t) { m.F.push_back({a, b, c2}); m.F.push_back({a, c2, d}); m.tag.push_back(t); m.tag.push_back(t); };
  f(1, 2, 6, 5, tag[0]); f(2, 3, 7, 6, tag[1]); f(3, 0, 4, 7, tag[2]); f(0, 1, 5, 4, tag[3]); f(3, 2, 1, 0, tag[4]); f(4, 5, 6, 7, tag[5]);
  return m;
}
double extentAlong(const Mesh& m, const Vec3d& p, const Vec3d& d, bool maxSide) { double e = maxSide ? -1e300 : 1e300; for (auto& v : m.V) { double s = (v.cast<double>() - p).dot(d); e = maxSide ? std::max(e, s) : std::min(e, s); } return e; }

/// Nach einer Booleschen Operation Ränder an ebenen Nachbarn exakt ausbilden (best effort) und Merkmale aktualisieren
void polish(Part& w, const std::set<int>& ids, const Progress& prog) {
  prune(w); std::set<int> live; for (int i : ids) if (w.find(i)) live.insert(i);
  if (!live.empty()) { Part t = w; try { Job j; j.snap = live; rebuildJob(t, j, prog); w = std::move(t); } catch (TopoError& e) { LOGI("cad", "Nacharbeit entfällt: %s", e.what()); } }
  finishEdit(w, live);
}
int planeUnder(const Part& w, const Vec3d& p, const Vec3d& axis, double cosLim) {     // Ebene, auf der der Punkt liegt
  int best = -1; double bd = 1e300; for (size_t i = 0; i < w.mesh.F.size(); i++) { Vec3d c = (w.mesh.V[w.mesh.F[i][0]] + w.mesh.V[w.mesh.F[i][1]] + w.mesh.V[w.mesh.F[i][2]]).cast<double>() / 3; double d = (c - p).squaredNorm(); if (d < bd) { bd = d; best = w.mesh.tag[i]; } }
  const Feature* f = best >= 0 ? w.find(best) : nullptr; return f && f->type == Type::Plane && f->axis.dot(axis) > cosLim ? best : -1; }

Part removed(const Part& part, int id, const Progress& prog, std::set<int>* touched = nullptr) {
  Part w = part; const Feature f = need(w, id); Job j;
  if (f.type == Type::Fillet) {
    const Feature *a = w.find(f.a), *b = w.find(f.b); if (!a || !b) throw Error("Die Nachbarflächen der Rundung sind nicht bekannt – sie kann nicht entfernt werden.");
    // Dreiecke der Rundung der näheren Ebene zuschlagen
    Surf sa = surfOf(*a), sb = surfOf(*b); Vec3d m = (f.concave ? -1 : 1) * (a->axis - b->axis);
    for (size_t i = 0; i < w.mesh.F.size(); i++) if (w.mesh.tag[i] == id) { Vec3d c = (w.mesh.V[w.mesh.F[i][0]] + w.mesh.V[w.mesh.F[i][1]] + w.mesh.V[w.mesh.F[i][2]]).cast<double>() / 3; Vec3d q = c - f.p; w.mesh.tag[i] = q.dot(m) > 0 ? -1000 - f.a : -1000 - f.b; }
    // erst nach der Übergangszuordnung umbenennen, damit rebuild nur Originalflächen erhält
    Part& p = w; Topo t = buildTopo(p.mesh); RebuildSpec sp; sp.h = medianEdge(p.mesh); sp.tol = p.tolerance; std::vector<int> tg = p.mesh.tag; for (int& x : tg) if (x <= -1000) x = -1000 - x;
    std::set<int> only{f.a, f.b}; sp.lab = absorbTransitions(p.mesh, t, tg, transitionWidth(p.tolerance, sp.h), sp.h, surfaces(p), 1e9, &only); sp.orig = p.mesh.tag;
    auto fo = [&](int x, int y) { if (x != y) sp.force.insert({std::min(x, y), std::max(x, y)}); }; fo(f.a, f.b);
    for (int n : f.neighbors) if (n != f.a && n != f.b) { const Feature* g = w.find(n); if (!g) continue; if (g->type != Type::Plane) sp.snap.insert(n); fo(f.a, n); fo(f.b, n); }
    for (int n : {f.a, f.b}) if (w.find(n)->exact) sp.snap.insert(n);
    w.features.erase(std::remove_if(w.features.begin(), w.features.end(), [&](const Feature& g) { return g.id == id; }), w.features.end());
    std::set<int> mu = sp.snap; mu.insert(f.a); mu.insert(f.b);
    rebuildPart(w, sp, mu, prog); if (touched) *touched = sp.snap; return w;
  }
  if (f.type == Type::Plane) throw Error("Eine einzelne Ebene kann nicht entfernt werden. Bitte Bohrung, Zapfen, Rundung, Tasche oder Kante wählen.");
  j.gone.insert(id);
  if (f.type == Type::Slot || f.type == Type::Rectangle) {
    j.gone.clear(); j.gone.insert(f.neighbors.begin(), f.neighbors.end()); if (!f.concave && f.type == Type::Rectangle) { const Feature& pl = need(w, f.a); (void)pl; }
    for (auto& g : w.features) if (g.type == Type::Fillet && j.gone.count(g.a) && j.gone.count(g.b)) j.gone.insert(g.id);
    // Boden: Ebene, die nur an die Wände grenzt
    for (auto& g : w.features) if (g.type == Type::Plane && !j.gone.count(g.id) && !g.neighbors.empty() && std::all_of(g.neighbors.begin(), g.neighbors.end(), [&](int n) { return j.gone.count(n) > 0; })) j.gone.insert(g.id);
  }
  if (isRound(f.type)) {
    // Kegelsenkung an einer Bohrung: Bohrung bis zur Ebene verlängern
    if (f.type == Type::Cone) for (int n : f.neighbors) { const Feature* g = w.find(n); if (g && isCyl(*g) && g->axis.cross(f.axis).norm() < 0.05 && f.neighbors.size() == 2) { Job r; r.snap.insert(n); for (auto& x : w.mesh.tag) (void)x; r.relabel[id] = n; rebuildJob(w, r, prog); if (touched) *touched = r.snap; return w; } }
    for (bool more = true; more;) { more = false; for (auto& g : w.features) if (isSurface(g) && !j.gone.count(g.id)) {
      bool nb = false; for (int n : g.neighbors) nb |= j.gone.count(n) > 0; if (!nb) continue;
      Vec3d d = g.p - f.p; bool co = isRound(g.type) && g.axis.cross(f.axis).norm() < 0.05 && (d - f.axis * d.dot(f.axis)).norm() < std::max(0.3, 3 * w.tolerance) && g.concave == f.concave && g.coverage > 300;
      bool enc = g.type == Type::Plane && std::all_of(g.neighbors.begin(), g.neighbors.end(), [&](int n) { return j.gone.count(n) > 0; });
      if (co || enc) { j.gone.insert(g.id); more = true; } } }
  }
  rebuildJob(w, j, prog); return w;
}

/// Bohrung/Welle bei Topologieänderung: altes Merkmal entfernen, exakt neu bohren/ansetzen
Part redrill(const Part& part, const Feature& nf, const Progress& prog) {
  if (nf.coverage < 330) throw TopoError("Teilzylinder");
  bool alone = true; for (int n : nf.neighbors) { const Feature* g = part.find(n); alone = alone && g && g->type == Type::Plane; } if (!alone) throw TopoError("Bohrung mit Senkung");
  int floorId = -1; Vec3d end = nf.p + nf.axis * nf.length;
  if (nf.type == Type::Shaft || !nf.through) for (int n : nf.neighbors) { const Feature* g = part.find(n); if (std::fabs(g->axis.dot(nf.axis)) > 0.98 && std::fabs((g->p - end).dot(nf.axis)) < 1.0) floorId = n; }
  Feature fl; if (floorId >= 0) fl = *part.find(floorId);
  Part w = removed(part, nf.id, prog); double r = nf.radius, len = nf.length; Mesh tool; bool add = nf.type == Type::Shaft;
  if (add) tool = cylinderTool(nf.p - nf.axis * 0.5, nf.axis, r, len + 0.5, nf.id, -1, floorId);
  else if (nf.through) { double lo = extentAlong(w.mesh, nf.p, nf.axis, false) - 1, hi = extentAlong(w.mesh, nf.p, nf.axis, true) + 1; tool = cylinderTool(nf.p + nf.axis * lo, nf.axis, r, hi - lo, nf.id, -1, -1); }
  else tool = cylinderTool(nf.p - nf.axis * 1.0, nf.axis, r, len + 1.0, nf.id, -1, floorId);
  w.mesh = booleanTool(w.mesh, tool, add);
  auto putF = [&](const Feature& x) { if (Feature* o = w.find(x.id)) *o = x; else w.features.push_back(x); }; putF(nf);
  if (floorId >= 0) { fl.axis = add ? nf.axis : Vec3d(-nf.axis); fl.p = end; putF(fl); }
  std::set<int> ids{nf.id}; if (floorId >= 0) ids.insert(floorId); 
  polish(w, ids, prog); return w;
}
[[noreturn]] void fail(const TopoError& e) { throw Error(std::string("Diese Änderung ist geometrisch nicht möglich, ohne angrenzende Flächen zu zerstören (") + e.what() + "). Bitte einen kleineren Wert wählen."); }

/// Achse einer noch nicht exakten Bohrung an nahezu senkrechte Nachbarebene bzw. deren Normale anpassen
void squareUp(Part& w, Feature& f) {
  if (f.exact) return; const Feature* best = nullptr;
  for (int n : f.neighbors) { const Feature* g = w.find(n); if (g && g->type == Type::Plane && std::fabs(g->axis.dot(f.axis)) > std::cos(rad(0.8)) && (!best || g->area > best->area)) best = g; }
  if (!best) return; Vec3d mid = f.p + f.axis * (0.5 * f.length), n = f.axis.dot(best->axis) > 0 ? best->axis : Vec3d(-best->axis); f.axis = n; f.p = mid - n * (0.5 * f.length);
}
const Feature* endPlane(const Part& w, const Feature& f) {        // Ebene am fernen Ende (Bohrungsgrund / Stirnfläche)
  const Feature* b = nullptr; double bd = std::max(1.0, 0.2 * f.length); for (int n : f.neighbors) { const Feature* g = w.find(n); if (!g || g->type != Type::Plane || std::fabs(g->axis.dot(f.axis)) < 0.98) continue; double d = std::fabs((g->p - f.p).dot(g->axis) / g->axis.dot(f.axis) - f.length); if (d < bd) { bd = d; b = g; } } return b; }

void slotEdit(Part& w, const Feature& s, double length, double width, std::set<int>& ch) {
  Feature *w0 = w.find(s.neighbors[0]), *w1 = w.find(s.neighbors[2]), *c0 = w.find(s.neighbors[1]), *c1 = w.find(s.neighbors[3]);
  if (!w0 || !w1 || !c0 || !c1) throw Error("Das Langloch ist nicht vollständig erkannt.");
  double W = set(width) ? width : s.width, L = set(length) ? length : s.length;
  if (W <= 0.05 || L < W + 0.02) throw Error("Die Länge des Langlochs muss größer als seine Breite sein.");
  Vec3d ax = c0->axis; Vec3d n = w0->axis; n = (n - ax * n.dot(ax)).normalized(); Vec3d v = n, u = ax.cross(n).normalized(); if (u.dot(s.u) < 0) u = -u;
  Vec3d c = s.p; auto put = [&](Feature* p, double off) { p->axis = v * (p->axis.dot(v) > 0 ? 1 : -1); p->p += v * ((c - p->p).dot(v) + off); };
  double s0 = (w0->p - c).dot(v) > 0 ? 1 : -1; put(w0, s0 * W / 2); put(w1, -s0 * W / 2);
  for (Feature* z : {c0, c1}) { double k = (z->p - c).dot(u) > 0 ? 1 : -1, h = (z->p - c).dot(ax); z->axis = z->axis.dot(ax) > 0 ? ax : Vec3d(-ax); z->p = c + u * (k * (L - W) / 2) + ax * h; z->radius = W / 2; }
  for (int i : s.neighbors) ch.insert(i);
}
}  // namespace

/// Umgebung (geänderte Flächen und ihre Nachbarn) exakt machen; false, wenn nichts mehr zu korrigieren ist
static thread_local int retryDepth = 0;      // höchstens eine Wiederholung
struct RetryScope { RetryScope() { retryDepth++; } ~RetryScope() { retryDepth--; } };
static bool exactSurroundings(Part& w, const std::set<int>& ch) {
  if (retryDepth) return false;
  CorrectOptions o; std::set<int> s = ch; for (int k = 0; k < 2; k++) { std::set<int> a = s; for (auto& f : w.features) if (isSurface(f)) for (int n : f.neighbors) if (a.count(n)) { s.insert(f.id); break; } }
  bool any = false; for (int i : s) if (const Feature* f = w.find(i)) if (isSurface(*f)) { o.only.push_back(i); any |= !f->exact; }
  if (!any) return false;
  // erst nur örtlich; bleibt dabei eine Fläche unvollständig, das ganze Teil korrigieren
  for (int k = 0; k < 2; k++) { Part q = w; try { if (k) o.only.clear(); correct(q, o); } catch (const Error&) { continue; }
    if (!k && std::any_of(o.only.begin(), o.only.end(), [&](int i) { const Feature* f = q.find(i); return !f || !f->exact; })) continue;
    w = std::move(q); return true; }
  return false; }

void edit(Part& part, int id, const Edit& e, const Progress& prog) {
  checkPart(part); Part w = part; Feature f0 = need(w, id); report(prog, 0.02f, "Änderung vorbereiten");
  if (f0.type == Type::Circle) {
    if (f0.b < 0 || !w.find(f0.b)) throw Error("Zu diesem Kreis gehört keine erkannte Bohrung oder Welle.");
    const Feature& c = *w.find(f0.b); Edit k = e;
    if (c.type == Type::Cone && set(e.diameter)) {     // Senkungsdurchmesser an der Oberfläche: Kegel entlang der Achse verschieben
      k.diameter = NAN; double s = (e.diameter / 2 - f0.radius) / std::tan(rad(c.angle)); Vec3d mv = -c.axis * s; k.move = e.move.allFinite() ? Vec3d(e.move + mv) : mv; }
    edit(part, f0.b, k, prog); return; }
  if (f0.type == Type::Freeform) throw Error("Freiformflächen können nicht über Maße geändert werden.");
  std::set<int> ch; Feature* f = w.find(id); bool any = false, topo = false;
  bool mv = e.move.allFinite() && e.move.norm() > 0;
  for (double v : {e.diameter, e.radius, e.width}) if (set(v) && !(v > 0) && !(f0.type == Type::Fillet && v == 0)) throw Error("Der Wert muss größer als null sein.");
  if (set(e.diameter) && e.diameter > 1e5) throw Error("Der Wert ist zu groß.");
  if (f0.type == Type::Slot || (isCyl(f0) && f0.coverage < 330 && !slotOf(w, id).empty())) {
    Feature s = f0; double L = e.length, W = e.width;
    if (f0.type != Type::Slot) { for (auto& g : w.features) if (g.type == Type::Slot && std::find(g.neighbors.begin(), g.neighbors.end(), id) != g.neighbors.end()) s = g; if (set(e.diameter)) { W = e.diameter; L = s.length + (W - s.width); } else L = NAN; }
    else if (set(e.diameter)) W = e.diameter;
    if (set(W) || set(L) || mv) { if (mv) { for (int n : s.neighbors) w.find(n)->p += e.move; s.p += e.move; } slotEdit(w, s, L, W, ch); any = true; }
  } else if (f0.type == Type::Rectangle) {
    if (f0.neighbors.size() != 4) throw Error("Das Rechteck ist nicht vollständig erkannt.");
    for (int n : f0.neighbors) need(w, n);
    auto size = [&](double v, bool alongU) { if (!set(v)) return; if (v <= 0) throw Error("Der Wert muss größer als null sein.");
      for (int k = 0; k < 2; k++) { Feature *a = w.find(f0.neighbors[k]), *b = w.find(f0.neighbors[k + 2]); if ((std::fabs(a->axis.dot(f0.u)) > 0.7) != alongU) continue;
        Vec3d n = a->axis; b->axis = -n; double da = (a->p - f0.p).dot(n), db = (b->p - f0.p).dot(n), m = 0.5 * (da + db), sg = da > db ? 1 : -1; a->p += n * (m + sg * v / 2 - da); b->p += n * (m - sg * v / 2 - db); ch.insert(a->id); ch.insert(b->id); any = true; } };
    size(e.length, true); size(e.width, false);
    if (mv) { for (int n : f0.neighbors) { w.find(n)->p += e.move; ch.insert(n); } any = true; }
  } else if (f0.type == Type::Edge) {
    if (set(e.angle)) {
      if (e.angle < 1 || e.angle > 179) throw Error("Der Winkel muss zwischen 1° und 179° liegen.");
      const Feature& a = need(w, f0.a); Feature* b = w.find(f0.b); if (!b) throw Error("Die zweite Fläche der Kante fehlt.");
      Vec3d d = f0.axis, x = f0.p; double ph = std::atan2(a.axis.cross(b->axis).dot(d), a.axis.dot(b->axis)), nw = std::copysign(kPi - rad(e.angle), ph);
      std::vector<Surf> s{surfOf(a), surfOf(*b)}; solvePoint(s, x); d = (a.axis.cross(b->axis) * (ph < 0 ? -1 : 1)).normalized();
      b->axis = (Eigen::AngleAxisd(nw, d) * a.axis).normalized(); b->p += b->axis * (x - b->p).dot(b->axis); ch.insert(b->id); any = true; }
    if (set(e.length)) throw Error("Die Kantenlänge ergibt sich aus den angrenzenden Flächen. Bitte Abstand der Flächen ändern.");
  } else {
    if (set(e.diameter)) { if (f->type != Type::Bore && f->type != Type::Shaft && f->type != Type::Sphere) throw Error("Dieses Merkmal hat keinen Durchmesser."); if (isCyl(*f)) squareUp(w, *f); f->radius = e.diameter / 2; ch.insert(id); any = true; }
    if (set(e.radius)) {
      if (f->type == Type::Fillet) { if (e.radius < 0.02) { removeFeature(part, id, prog); return; } const Feature *a = w.find(f->a), *b = w.find(f->b); if (!a || !b || a->type != Type::Plane || b->type != Type::Plane) throw Error("Der Radius dieser Rundung kann nur zwischen zwei Ebenen geändert werden."); f->radius = e.radius; }
      else if (isCyl(*f) || f->type == Type::Sphere) { if (isCyl(*f)) squareUp(w, *f); f->radius = e.radius; } else throw Error("Dieses Merkmal hat keinen Radius.");
      ch.insert(id); any = true; }
    if (set(e.length)) {
      if (e.length <= 0) throw Error("Der Wert muss größer als null sein.");
      if (!isCyl(*f)) throw Error("Die Länge dieses Merkmals ergibt sich aus den Nachbarflächen.");
      if (f->type == Type::Bore && f->through) throw Error("Eine Durchgangsbohrung hat keine einstellbare Tiefe. Die Tiefe ergibt sich aus der Materialdicke.");
      squareUp(w, *f); const Feature* g = endPlane(w, *f); Feature* gw = g ? w.find(g->id) : nullptr;
      if (!gw) throw Error(f->type == Type::Bore ? "Der Bohrungsgrund ist nicht eben erkannt – die Tiefe kann nicht exakt gesetzt werden." : "Die Stirnfläche ist nicht eben erkannt – die Höhe kann nicht exakt gesetzt werden.");
      // Bezug: Eintrittsebene
      double s0 = 0; for (int n : f->neighbors) { const Feature* q = w.find(n); if (q && q != gw && q->type == Type::Plane && std::fabs(q->axis.dot(f->axis)) > 0.98) { double s = (q->p - f->p).dot(q->axis) / q->axis.dot(f->axis); if (std::fabs(s) < 1.0) s0 = s; } }
      gw->axis = gw->axis.dot(f->axis) > 0 ? f->axis : Vec3d(-f->axis); Vec3d tgt = f->p + f->axis * (s0 + e.length); gw->p += f->axis * (tgt - gw->p).dot(f->axis); f->p += f->axis * s0; f->length = e.length; ch.insert(id); ch.insert(gw->id); any = true; }
    if (set(e.angle)) { if (f->type != Type::Cone) throw Error("Dieses Merkmal hat keinen einstellbaren Winkel."); if (e.angle < 1 || e.angle > 85) throw Error("Der halbe Öffnungswinkel muss zwischen 1° und 85° liegen.");
      // Radius an der weiten Öffnung bleibt erhalten
      double R = f->radius + f->length * std::tan(rad(f->angle)); f->p += f->axis * f->length; f->radius = R; f->angle = e.angle; ch.insert(id); any = true; }
    if (set(e.offset)) { if (f->type != Type::Plane) throw Error("Nur ebene Flächen können versetzt werden."); f->p += f->axis * e.offset; ch.insert(id); any = true; }
    if (mv) { if (f->type == Type::Fillet) throw Error("Rundungen folgen ihren Nachbarflächen und können nicht verschoben werden."); if (isCyl(*f)) squareUp(w, *f); f->p += e.move; ch.insert(id); any = true;
      if (isRound(f->type)) for (int n : f0.neighbors) { Feature* g = w.find(n); if (g && isRound(g->type) && g->axis.cross(f0.axis).norm() < 0.03 && f0.type != Type::Cone) { g->p += e.move; ch.insert(n); } } }
    if (e.alignTo >= 0) {
      if (e.alignTo == id) throw Error("Bitte ein anderes Merkmal als Bezug wählen."); const Feature r = need(w, e.alignTo);
      if (f->type == Type::Sphere || f->type == Type::Fillet) throw Error("Dieses Merkmal hat keine ausrichtbare Achse.");
      if (r.type == Type::Sphere && e.alignMode != 2) throw Error("Eine Kugel hat keine Richtung als Bezug.");
      Vec3d t = r.axis, d = f->axis, c = f->type == Type::Plane ? f->p : Vec3d(f->p + d * (0.5 * f->length));
      if (e.alignMode == 1) { Vec3d n = d - t * t.dot(d); if (n.norm() < 0.05) throw Error("Die Richtungen sind nahezu parallel – rechtwinkliges Ausrichten ist nicht eindeutig."); d = n.normalized(); }
      else { if (e.alignMode == 2 && (!isRound(f->type) || r.type == Type::Plane)) throw Error("Koaxial ausrichten geht nur zwischen Bohrungen, Wellen und Kegeln."); if (r.type != Type::Sphere) { if (std::fabs(d.dot(t)) < 0.2) throw Error("Die Richtungen stehen nahezu rechtwinklig – paralleles Ausrichten ist nicht möglich."); d = d.dot(t) > 0 ? t : Vec3d(-t); } }
      if (e.alignMode == 2) { Vec3d q = c - r.p; Vec3d ax = r.type == Type::Sphere ? d : r.axis; c = r.p + ax * q.dot(ax); }
      double half = f->type == Type::Plane ? 0 : 0.5 * f->length; f->axis = d; f->p = c - d * half; ch.insert(id); any = true; }
  }
  if (!any) throw Error("Für dieses Merkmal wurde kein änderbarer Wert angegeben.");
  const std::set<int> direct = ch; follow(w, ch); Feature want = f ? *f : f0;
  auto sub = [&](float a, const char* s) { return !prog || prog(0.05f + 0.85f * a, s); };
  try { Part q = w; Job j; j.snap = ch; j.old = surfaces(part); rebuildJob(q, j, sub); finishEdit(q, ch); w = std::move(q); }
  catch (TopoError& te) {
    Part c = part; if (exactSurroundings(c, ch)) { LOGI("cad", "Umbau nicht möglich (%s) – Umgebung wird zuerst korrigiert", te.what()); RetryScope rs; edit(c, id, e, prog); part = std::move(c); return; }
    topo = isCyl(f0) && direct.size() == 1 && e.alignTo < 0; if (!topo) fail(te);
    LOGI("cad", "Umbau nicht möglich (%s) – Boolesche Operation", te.what());
    try { Feature nf = want; nf.exact = true; Part q = part; if (Feature* o = q.find(id)) { o->neighbors = f0.neighbors; } w = redrill(q, nf, sub); if (!w.find(id)) throw Error("Die Bohrung liegt nach der Änderung außerhalb des Teils."); } catch (TopoError& t2) { fail(t2); }
  }
  if (isSurface(f0)) { const Feature* r = w.find(id); if (!r || r->area <= 0) throw Error("Das Merkmal würde durch diese Änderung verschwinden. Bitte einen anderen Wert wählen."); }
  report(prog, 1.f, "Fertig"); part = std::move(w);
}

void setDistance(Part& part, int ia, int ib, double dist, const Progress& prog) {
  checkPart(part); Part w = part; Feature A = need(w, ia); if (ia == ib) throw Error("Bitte zwei verschiedene Merkmale wählen."); need(w, ib);
  if (!(dist >= 0)) throw Error("Der Abstand darf nicht negativ sein.");
  auto res = [&](int i) { const Feature& f = need(w, i); return f.type == Type::Circle && f.b >= 0 ? f.b : i; }; ia = res(ia); ib = res(ib); A = need(w, ia); Feature* b = w.find(ib); Feature b0 = *b; std::set<int> ch{ib};
  bool pa = A.type == Type::Plane, pb = b->type == Type::Plane, ra = isRound(A.type) || A.type == Type::Sphere, rb = isRound(b->type) || b->type == Type::Sphere;
  if (pa && pb) {
    double c = A.axis.dot(b->axis); if (std::fabs(c) < std::cos(rad(5))) throw Error("Die beiden Ebenen sind nicht parallel.");
    b->axis = c > 0 ? A.axis : Vec3d(-A.axis); double s = (b->p - A.p).dot(A.axis); b->p += A.axis * (std::copysign(dist, s) - s);
  } else if (ra && rb) {
    bool sa = A.type == Type::Sphere, sb = b->type == Type::Sphere; Vec3d ax = sa ? (sb ? Vec3d(Vec3d::Zero()) : b->axis) : A.axis;
    if (!sa && !sb) { double c = A.axis.dot(b->axis); if (std::fabs(c) < std::cos(rad(5))) throw Error("Die beiden Achsen sind nicht parallel."); Vec3d mid = b->p + b->axis * (0.5 * b->length); b->axis = c > 0 ? A.axis : Vec3d(-A.axis); b->p = mid - b->axis * (0.5 * b->length); }
    Vec3d d = b->p - A.p; d -= ax * d.dot(ax); double l = d.norm(); if (l < 1e-6) throw Error("Die Achsen liegen aufeinander – die Richtung für den Abstand ist nicht eindeutig."); b->p += d / l * (dist - l);
  } else if (pa && rb) { if (b->type != Type::Sphere && std::fabs(A.axis.dot(b->axis)) > std::sin(rad(5))) throw Error("Die Achse verläuft nicht parallel zur Ebene."); if (b->type != Type::Sphere) { b->axis = (b->axis - A.axis * A.axis.dot(b->axis)).normalized(); } double s = (b->p - A.p).dot(A.axis); b->p += A.axis * (std::copysign(dist, s) - s); }
  else if (ra && pb) { if (A.type != Type::Sphere) { if (std::fabs(A.axis.dot(b->axis)) > std::sin(rad(5))) throw Error("Die Achse verläuft nicht parallel zur Ebene."); b->axis = (b->axis - A.axis * A.axis.dot(b->axis)).normalized(); } double s = (b->p - A.p).dot(b->axis); b->p += b->axis * (std::copysign(dist, s) - s); }
  else throw Error("Zwischen diesen Merkmalen kann kein Abstand gesetzt werden.");
  Vec3d shift = b->p - b0.p;
  if (rb) { std::vector<int> sl = b0.coverage < 330 ? slotOf(w, ib) : std::vector<int>{}; if (!sl.empty()) { for (int n : sl) if (n != ib) { w.find(n)->p += shift; ch.insert(n); } }
    else for (int n : b0.neighbors) { Feature* g = w.find(n); if (g && isRound(g->type) && g->axis.cross(b0.axis).norm() < 0.03) { g->p += shift; ch.insert(n); } } }
  Feature want = *b; follow(w, ch);
  auto sub = [&](float a, const char* s) { return !prog || prog(0.05f + 0.85f * a, s); };
  try { Part q = w; Job j; j.snap = ch; j.old = surfaces(part); rebuildJob(q, j, sub); finishEdit(q, ch); w = std::move(q); }
  catch (TopoError& te) {
    { Part c = part; if (exactSurroundings(c, ch)) { RetryScope rs; setDistance(c, ia, ib, dist, prog); part = std::move(c); return; } }
    if (!isCyl(b0) || ch.size() != 1) fail(te); try { want.exact = true; w = redrill(part, want, sub); } catch (TopoError& t2) { fail(t2); } }
  if (!w.find(ib)) throw Error("Das Merkmal würde durch diese Änderung verschwinden.");
  part = std::move(w);
}

void removeFeature(Part& part, int id, const Progress& prog) {
  checkPart(part); Feature f = need(part, id); report(prog, 0.02f, "Merkmal entfernen");
  if (f.type == Type::Circle) { if (f.b < 0 || !part.find(f.b)) throw Error("Zu diesem Kreis gehört kein entfernbares Merkmal."); removeFeature(part, f.b, prog); return; }
  if (f.type == Type::Edge) throw Error("Eine Kante kann nicht entfernt werden. Bitte die angrenzende Fläche ändern.");
  if (isCyl(f) && f.coverage < 330) for (auto& g : part.features) if (g.type == Type::Slot && std::find(g.neighbors.begin(), g.neighbors.end(), id) != g.neighbors.end()) { removeFeature(part, g.id, prog); return; }
  if (f.type == Type::Rectangle && !f.concave) { const Feature* a = part.find(f.a); double s = 0; for (int n : f.neighbors) { const Feature* g = part.find(n); if (g) s += g->area; } (void)a; if (s > 0.25 * [&] { double t = 0; for (auto& g : part.features) if (isSurface(g)) t += g.area; return t; }()) throw Error("Der Grundkörper kann nicht entfernt werden."); }
  std::set<int> tch; Part w;
  try { w = removed(part, id, [&](float a, const char* s) { return !prog || prog(0.05f + 0.85f * a, s); }, &tch); }
  catch (TopoError& e) {
    // Rand grenzt an Freiform o. ä.: Flächen entfernen und Öffnungen glatt verschließen
    if (!isRound(f.type) && f.type != Type::Sphere) throw Error(std::string("Dieses Merkmal kann hier nicht entfernt werden (") + e.what() + ").");
    w = part; Mesh& m = w.mesh; std::vector<uint8_t> old(m.V.size(), 0); Topo t = buildTopo(m); std::vector<int> lab = absorbTransitions(m, t, m.tag, transitionWidth(w.tolerance, medianEdge(m)), medianEdge(m), surfaces(w), 1e9, nullptr);
    // vorhandene offene Ränder merken und nicht verschließen
    Mesh r; r.V = m.V; r.C = m.C; for (size_t i = 0; i < m.F.size(); i++) if (lab[i] != id) { r.F.push_back(m.F[i]); r.tag.push_back(m.tag[i]); } cleanMesh(r); (void)old;
    size_t borderBefore = 0; for (auto& q : t.ff) for (int k = 0; k < 3; k++) borderBefore += q[k] < 0; if (borderBefore) throw Error("Dieses Merkmal grenzt an Freiformflächen und kann am offenen Netz nicht entfernt werden. Bitte zuerst Löcher schließen.");
    int cnt = 0; { Topo q = buildTopo(r); std::vector<int> comp(r.F.size(), -1), st; std::vector<double> ar; for (size_t i = 0; i < comp.size(); i++) if (comp[i] < 0) { comp[i] = cnt; st.assign(1, (int)i); double a = 0; for (size_t k = 0; k < st.size(); k++) { a++; for (int x = 0; x < 3; x++) { int g = q.ff[st[k]][x]; if (g >= 0 && comp[g] < 0) { comp[g] = cnt; st.push_back(g); } } } ar.push_back(a); cnt++; } int best = (int)(std::max_element(ar.begin(), ar.end()) - ar.begin()); std::vector<Vec3i> F; std::vector<int> T; for (size_t i = 0; i < comp.size(); i++) if (comp[i] == best) { F.push_back(r.F[i]); T.push_back(r.tag[i]); } r.F.swap(F); r.tag.swap(T); cleanMesh(r); }
    closeOpen(r); cleanMesh(r); std::string why; if (!isCleanManifold(r, &why)) throw Error("Die Öffnung konnte nicht sauber verschlossen werden."); w.mesh = std::move(r);
  }
  finishEdit(w, tch); report(prog, 1.f, "Fertig"); part = std::move(w);
}

void addBore(Part& part, const Vec3d& point, const Vec3d& axis, double dia, double depth, const Progress& prog) {
  if (part.mesh.empty()) throw Error("Kein Modell geladen."); if (!(dia > 0.05) || axis.norm() < 1e-9) throw Error("Bitte einen gültigen Durchmesser angeben.");
  Part w = part; if (w.mesh.tag.size() != w.mesh.F.size()) w.mesh.tag.assign(w.mesh.F.size(), -1); w.mesh.N.clear();
  Vec3d a = axis.normalized(), p = point; int pl = planeUnder(w, p, a, std::cos(rad(3))); if (pl >= 0) { a = w.find(pl)->axis; p = surfOf(*w.find(pl)).project(p); }
  int id = nextId(w), fid = id + 1; bool thr = depth <= 0; double top = std::max(1.0, extentAlong(w.mesh, p, a, true) + 1), bot = thr ? -extentAlong(w.mesh, p, a, false) + 1 : depth;
  if (pl >= 0 && !thr) top = 1.0;
  if (!thr) top = std::min(top, std::max(1.0, dia));
  Mesh tool = cylinderTool(p + a * top, -a, dia / 2, top + bot, id, -1, thr ? -1 : fid);
  report(prog, 0.1f, "Bohren"); w.mesh = booleanTool(w.mesh, tool, false);
  Feature f; f.id = id; f.type = Type::Bore; f.p = p; f.axis = -a; f.radius = dia / 2; f.concave = true; f.through = thr; f.length = bot; f.confidence = 1; f.exact = true; f.coverage = 360; w.features.push_back(f);
  std::set<int> ids{id}; if (!thr) { Feature g; g.id = fid; g.type = Type::Plane; g.p = p - a * depth; g.axis = a; g.confidence = 1; g.exact = true; w.features.push_back(g); ids.insert(fid); }
  if (std::find(w.mesh.tag.begin(), w.mesh.tag.end(), id) == w.mesh.tag.end()) throw Error("Die Bohrung trifft das Teil an dieser Stelle nicht.");
  if (w.tolerance <= 0) w.tolerance = 0.05;
  polish(w, ids, [&](float x, const char* s) { return !prog || prog(0.5f + 0.45f * x, s); }); report(prog, 1.f, "Fertig"); part = std::move(w);
}

void addShaft(Part& part, const Vec3d& point, const Vec3d& axis, double dia, double height, const Progress& prog) {
  if (part.mesh.empty()) throw Error("Kein Modell geladen."); if (!(dia > 0.05) || !(height > 0.01) || axis.norm() < 1e-9) throw Error("Bitte gültigen Durchmesser und gültige Höhe angeben.");
  Part w = part; if (w.mesh.tag.size() != w.mesh.F.size()) w.mesh.tag.assign(w.mesh.F.size(), -1); w.mesh.N.clear(); if (w.tolerance <= 0) w.tolerance = 0.05;
  Vec3d a = axis.normalized(), p = point; int pl = planeUnder(w, p, a, std::cos(rad(3))); if (pl >= 0) { a = w.find(pl)->axis; p = surfOf(*w.find(pl)).project(p); }
  int id = nextId(w), fid = id + 1; double emb = std::max(0.3, 3 * w.tolerance); if (pl < 0) emb = std::max(emb, 0.15 * dia);
  report(prog, 0.1f, "Zapfen ansetzen"); w.mesh = booleanTool(w.mesh, cylinderTool(p - a * emb, a, dia / 2, height + emb, id, -1, fid), true);
  Feature f; f.id = id; f.type = Type::Shaft; f.p = p; f.axis = a; f.radius = dia / 2; f.length = height; f.confidence = 1; f.exact = true; f.coverage = 360; w.features.push_back(f);
  Feature g; g.id = fid; g.type = Type::Plane; g.p = p + a * height; g.axis = a; g.confidence = 1; g.exact = true; w.features.push_back(g);
  polish(w, {id, fid}, [&](float x, const char* s) { return !prog || prog(0.5f + 0.45f * x, s); }); report(prog, 1.f, "Fertig"); part = std::move(w);
}

void addBox(Part& part, const Vec3d& point, const Vec3d& axis, const Vec3d& u0, double L, double W, double H, const Progress& prog) {
  if (part.mesh.empty()) throw Error("Kein Modell geladen."); if (!(L > 0.05) || !(W > 0.05) || !(std::fabs(H) > 0.01) || axis.norm() < 1e-9) throw Error("Bitte gültige Maße (Länge, Breite, Höhe) angeben.");
  Part w = part; if (w.mesh.tag.size() != w.mesh.F.size()) w.mesh.tag.assign(w.mesh.F.size(), -1); w.mesh.N.clear(); if (w.tolerance <= 0) w.tolerance = 0.05;
  Vec3d a = axis.normalized(), p = point; int pl = planeUnder(w, p, a, std::cos(rad(3))); if (pl >= 0) { a = w.find(pl)->axis; p = surfOf(*w.find(pl)).project(p); }
  Vec3d u = u0 - a * a.dot(u0); if (u.norm() < 1e-6) { Vec3d t; frameOf(a, u, t); } u.normalize(); Vec3d v = a.cross(u);
  bool add = H > 0; int id = nextId(w); double emb = add ? std::max(0.3, 3 * w.tolerance) : 1.0;
  int tags[6] = {id, id + 1, id + 2, id + 3, add ? -1 : id + 4, add ? id + 4 : -1};
  Mesh tool = add ? boxTool(p - a * emb, a, u, L, W, H + emb, tags) : boxTool(p + a * H, a, u, L, W, -H + emb, tags);
  report(prog, 0.1f, add ? "Quader ansetzen" : "Tasche ausschneiden"); w.mesh = booleanTool(w.mesh, tool, add);
  const Vec3d nn[4] = {u, v, -u, -v}; double sg = add ? 1 : -1; std::set<int> ids;
  for (int i = 0; i < 5; i++) { Feature g; g.id = id + i; g.type = Type::Plane; g.confidence = 1; g.exact = true; if (i < 4) { g.p = p + nn[i] * ((i & 1 ? W : L) / 2) + a * (H / 2); g.axis = nn[i] * sg; } else { g.p = p + a * H; g.axis = a; } w.features.push_back(g); ids.insert(g.id); }
  std::set<int> live(w.mesh.tag.begin(), w.mesh.tag.end()); bool hit = false; for (int i : ids) hit |= live.count(i) > 0; if (!hit) throw Error("Der Körper trifft das Teil an dieser Stelle nicht.");
  polish(w, ids, [&](float x, const char* s) { return !prog || prog(0.5f + 0.45f * x, s); }); report(prog, 1.f, "Fertig"); part = std::move(w);
}
}  // namespace scany::cad
