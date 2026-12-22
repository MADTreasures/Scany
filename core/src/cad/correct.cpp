// Parameterausgleich unter Nebenbedingungen und exakte Korrektur des Netzes.
#include <Eigen/Dense>
#include <algorithm>
#include "base/log.h"
#include "cad/cad_internal.h"

namespace scany::cad {

void applyFilletGeometry(Part& part) {
  for (auto& f : part.features) if (f.type == Type::Fillet) {
    const Feature *A = part.find(f.a), *B = part.find(f.b);
    if (!A || !B || A->type != Type::Plane || B->type != Type::Plane) continue;
    Vec3d d = A->axis.cross(B->axis); if (d.norm() < 0.02) continue; d.normalize(); if (d.dot(f.axis) < 0) d = -d;
    double sg = f.concave ? 1 : -1; Mat3d M; M.row(0) = A->axis.transpose(); M.row(1) = B->axis.transpose(); M.row(2) = d.transpose();
    f.p = M.inverse() * Vec3d(A->axis.dot(A->p) + sg * f.radius, B->axis.dot(B->p) + sg * f.radius, d.dot(f.p)); f.axis = d;
  }
}

/// Teilzylinder exakt tangential an angrenzende parallele Wände legen (Langloch, abgerundete Enden)
static void applyTangency(Part& part, const std::set<int>& sel) {
  double lim = std::max(3 * part.tolerance, 0.08);
  for (auto& f : part.features) if ((f.type == Type::Bore || f.type == Type::Shaft) && sel.count(f.id) && f.coverage < 340) {
    std::vector<const Feature*> t;
    for (int n : f.neighbors) { const Feature* g = part.find(n); if (g && g->type == Type::Plane && std::fabs(g->axis.dot(f.axis)) < 1e-6 && std::fabs(std::fabs((f.p - g->p).dot(g->axis)) - f.radius) < std::max(lim, 0.06 * f.radius)) t.push_back(g); }
    if (t.size() >= 2 && t[0]->axis.dot(t[1]->axis) < -1 + 1e-9) {
      double a = (t[0]->p - f.p).dot(t[0]->axis), b = (t[1]->p - f.p).dot(t[0]->axis); f.radius = 0.5 * std::fabs(a - b); f.p += t[0]->axis * 0.5 * (a + b);
    } else if (t.size() == 1) { double d = (f.p - t[0]->p).dot(t[0]->axis); f.p += t[0]->axis * (std::copysign(f.radius, d) - d); }
  }
}

void adjustParameters(Part& part, const CorrectOptions& o) {
  std::set<int> sel; for (auto& f : part.features) if (isSurface(f) && (o.only.empty() || std::find(o.only.begin(), o.only.end(), f.id) != o.only.end())) sel.insert(f.id);
  Topo t = buildTopo(part.mesh); double T = rad(std::clamp(o.angleTol, 0.0, 10.0));
  std::vector<Feature*> ord; for (auto& f : part.features) if (isSurface(f) && f.type != Type::Fillet) ord.push_back(&f);
  std::stable_sort(ord.begin(), ord.end(), [&](Feature* a, Feature* b) { if (a->exact != b->exact) return a->exact; if ((a->type == Type::Plane) != (b->type == Type::Plane)) return a->type == Type::Plane; return a->area > b->area; });
  auto pts = [&](const Feature& f) { return regionPoints(part.mesh, t, part.mesh.tag, f.id, true, 8000); };
  auto rmsOf = [](const FitPts& q, const Surf& s) { double e = 0; for (auto& x : q.x) { double d = s.dist(x); e += d * d; } return std::sqrt(e / std::max<size_t>(1, q.x.size())); };
  auto store = [](Feature& f, const Surf& s) { double shift = (f.p - s.p).dot(s.n); f.axis = s.n; if (s.k == SK::Plane) f.p = s.p; else if (s.k == SK::Sphere) { f.p = s.p; f.axis = Vec3d::UnitZ(); f.radius = s.r; } else { f.p = s.p + s.n * shift; f.radius = s.k == SK::Cone ? s.r + shift * std::tan(s.al) : s.r; if (s.k == SK::Cone) f.angle = deg(s.al); } };
  // --- Richtungen ---
  std::vector<Feature*> ref;
  if (o.parallelPerpendicular) for (Feature* f : ord) {
    if (f->type == Type::Sphere) continue;
    if (!sel.count(f->id) || f->exact) { ref.push_back(f); continue; }
    Vec3d d = f->axis, n = d; bool par = false;
    // kleine Flächen haben unsichere Richtungen -> Winkeltoleranz passend erweitern (Reststreuung wird unten geprüft)
    double ext = f->type == Type::Plane ? std::sqrt(std::max(f->area, 1e-6)) : std::max(f->length, 1e-3), Tf = T * (1 + 4 * part.tolerance / ext) * (f->type != Type::Plane && f->coverage < 210 ? 2.0 : 1.0); // Wände neben tangentialen Teilzylindern (Langloch) werden von deren Randzone leicht verdreht
    if (f->type == Type::Plane) for (int nb : f->neighbors) if (const Feature* g = part.find(nb)) if ((g->type == Type::Bore || g->type == Type::Shaft) && g->coverage < 210 && std::fabs(g->axis.dot(d)) < 0.1) { Tf *= 1.5; break; }
    Tf = std::min(Tf, std::max(T, rad(5)));
    double best = std::cos(Tf);
    // zuverlässigster Bezug zuerst (exakte, dann große ebene Flächen), nicht der zufällig ähnlichste
    for (Feature* r : ref) { double c = d.dot(r->axis); if (std::fabs(c) > best) { n = c > 0 ? r->axis : Vec3d(-r->axis); par = true; break; } }
    if (!par) {
      const Feature* r1 = nullptr;
      for (Feature* r : ref) if (std::fabs(d.dot(r->axis)) < std::sin(Tf)) {
        if (!r1) { r1 = r; n = (d - r->axis * d.dot(r->axis)).normalized(); }
        else if (std::fabs(r->axis.dot(r1->axis)) < 0.999) { Vec3d c = r1->axis.cross(r->axis).normalized(); if (std::fabs(c.dot(d)) > std::cos(Tf)) { n = c.dot(d) > 0 ? c : Vec3d(-c); break; } }
      }
      if (o.roundDimensions && f->type == Type::Plane) for (Feature* r : ref) if (r->type == Type::Plane) {   // Winkel auf volle 5 Grad
        double an = deg(std::acos(std::clamp(n.dot(r->axis), -1.0, 1.0))), tg = std::round(an / 5) * 5; if (tg < 1 || tg > 179 || std::fabs(tg - 90) < 1 || std::fabs(an - tg) > std::min(0.6, o.angleTol)) continue;
        Vec3d ax = r->axis.cross(n).normalized(); n = Eigen::AngleAxisd(rad(tg), ax) * r->axis; break; }
    }
    if ((n - d).norm() > 1e-15) {
      FitPts q = pts(*f); Surf s = surfOf(*f), u = s; double r0 = rmsOf(q, s), r1 = 1e300; u.n = n;
      if (q.x.size() >= 8) { Vec3d c = Vec3d::Zero(); for (auto& x : q.x) c += x; c /= (double)q.x.size(); double tt = (c - s.p).dot(s.n); u.p = s.p + s.n * tt; if (s.k == SK::Cone) u.r += tt * std::tan(s.al); if (refine(q, u, nullptr, true)) r1 = rmsOf(q, u); }
      if (r1 < 1.6 * r0 + 0.35 * part.tolerance) store(*f, u);
    }
    ref.push_back(f);
  }
  // --- koaxial ---
  if (o.coaxial) for (size_t i = 0; i < ord.size(); i++) {
    Feature* a = ord[i]; if (!isRound(a->type) || a->coverage < 200) continue;
    for (size_t j = 0; j < ord.size(); j++) if (j != i) {
      Feature* b = ord[j]; if (!sel.count(b->id) || b->exact) continue;
      bool sph = b->type == Type::Sphere; if (!sph && (!isRound(b->type) || (b->area > a->area && !a->exact) || a->axis.cross(b->axis).norm() > (o.parallelPerpendicular ? 1e-9 : std::sin(T)))) continue;
      Vec3d d = b->p - a->p, off = d - a->axis * d.dot(a->axis); double l = off.norm(); if (l < 1e-12 || l > std::max(1.5 * part.tolerance, 0.12)) continue;
      FitPts q = pts(*b); Surf s = surfOf(*b), u = s; if (!sph) u.n = a->axis.dot(s.n) > 0 ? a->axis : Vec3d(-a->axis); u.p = s.p - off; double r0 = rmsOf(q, s);
      if (q.x.size() < 8 || !refine(q, u, nullptr, true, true) || rmsOf(q, u) > 1.6 * r0 + 0.35 * part.tolerance) continue;
      store(*b, u);
    }
  }
  // --- koplanar ---
  if (o.parallelPerpendicular) for (size_t i = 0; i < ord.size(); i++) for (size_t j = i + 1; j < ord.size(); j++) {
    Feature *a = ord[i], *b = ord[j]; if (a->type != Type::Plane || b->type != Type::Plane || !sel.count(b->id) || b->exact) continue;
    double d = (b->p - a->p).dot(a->axis); if (a->axis.dot(b->axis) > 1 - 1e-12 && std::fabs(d) < 0.35 * part.tolerance) b->p -= a->axis * d; }
  // --- runde Maße ---
  if (o.roundDimensions) {
    double unc = std::max(0.015, 0.8 * part.noise);
    std::vector<Feature*> done;
    for (Feature* f : ord) {
      bool mv = sel.count(f->id) && !f->exact;
      if (mv && (f->type == Type::Bore || f->type == Type::Shaft)) f->radius = suggestDimension(2 * f->radius, unc) / 2;
      if (mv && f->type == Type::Sphere) f->radius = suggestDimension(2 * f->radius, 1.5 * unc) / 2;
      if (mv && f->type == Type::Cone) { double g = std::round(f->angle * 2) / 2, g5 = std::round(f->angle / 5) * 5; f->angle = std::fabs(g5 - f->angle) < 1 ? g5 : std::fabs(g - f->angle) < 0.25 ? g : f->angle; }
      if (f->type == Type::Plane) { if (mv) for (Feature* r : done) if (std::fabs(r->axis.dot(f->axis)) > 1 - 1e-12) { double d = (f->p - r->p).dot(r->axis), g = suggestDimension(d, unc); if (std::fabs(d) > 0.05) f->p += r->axis * (g - d); break; } done.push_back(f); }
    }
    for (auto& f : part.features) if (f.type == Type::Fillet && sel.count(f.id) && !f.exact) f.radius = suggestDimension(f.radius, 2 * unc);
  }
  applyTangency(part, sel);
  applyFilletGeometry(part);
}

std::set<int> rebuildPart(Part& part, RebuildSpec sp, const std::set<int>& must, const Progress& prog) {
  std::set<int> frozen; std::map<int, Surf> surf = surfaces(part);
  for (int tries = 0;; tries++) {
    try {
      Mesh m = rebuild(part.mesh, surf, sp, prog);
      part.mesh = std::move(m); return frozen;
    } catch (TopoError& e) {
      LOGW("cad", "Aufbau: %s (Fläche %d)", e.what(), e.region);
      int r = e.region;
      if (r < 0 || must.count(r) || frozen.count(r) || tries > 24) throw;
      frozen.insert(r); sp.snap.erase(r);
      for (size_t i = 0; i < sp.lab.size(); i++) if (sp.lab[i] == r) sp.lab[i] = kFree;
    }
  }
}

void correct(Part& part, const CorrectOptions& o, const Progress& prog) {
  Part w = part;
  if (w.mesh.tag.size() != w.mesh.F.size()) throw Error("Bitte zuerst die Geometrieerkennung ausführen.");
  report(prog, 0.02f, "Maße ausgleichen");
  adjustParameters(w, o);
  RebuildSpec sp; Topo t = buildTopo(w.mesh); sp.h = medianEdge(w.mesh); sp.tol = w.tolerance;
  std::set<int> sel; for (auto& f : w.features) if (isSurface(f) && f.area > 0 && (o.only.empty() || std::find(o.only.begin(), o.only.end(), f.id) != o.only.end())) sel.insert(f.id);
  if (sel.empty()) throw Error("Keine erkannten Flächen vorhanden, die korrigiert werden können.");
  sp.snap = sel; sp.orig = w.mesh.tag;
  sp.lab = absorbTransitions(w.mesh, t, w.mesh.tag, transitionWidth(w.tolerance, sp.h), sp.h, surfaces(w), w.tolerance, o.only.empty() ? nullptr : &sel);
  report(prog, 0.1f, "Netz exakt aufbauen");
  std::set<int> frozen;
  try { frozen = rebuildPart(w, sp, {}, [&](float f, const char* s) { return !prog || prog(0.1f + 0.75f * f, s); }); }
  catch (TopoError& e) { throw Error(std::string("Die Geometrie konnte nicht exakt aufgebaut werden (") + e.what() + "). Bitte Merkmale einzeln korrigieren oder den Scan zuerst glätten."); }
  if (!frozen.empty() && frozen.size() >= sel.size()) throw Error("Die Geometrie konnte nicht exakt aufgebaut werden. Bitte Merkmale einzeln korrigieren.");
  std::set<int> live(w.mesh.tag.begin(), w.mesh.tag.end());
  for (auto& f : w.features) if (sel.count(f.id) && !frozen.count(f.id)) f.exact = true;
  w.features.erase(std::remove_if(w.features.begin(), w.features.end(), [&](const Feature& f) { return isSurface(f) && !live.count(f.id); }), w.features.end());
  report(prog, 0.9f, "Merkmale aktualisieren");
  updateFeatures(w, true);
  report(prog, 1.f, "Fertig");
  part = std::move(w);
}
}  // namespace scany::cad
