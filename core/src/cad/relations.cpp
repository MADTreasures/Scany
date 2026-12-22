// Beziehungen zwischen Merkmalen und Vorschläge für runde Maße.
#include <algorithm>
#include "cad/cad_internal.h"
namespace scany::cad {

double suggestDimension(double v, double unc) {
  if (!std::isfinite(v) || v == 0) return v;
  double tol = std::max(3 * std::fabs(unc), 0.004), a = std::fabs(v);
  for (double s : {10.0, 5.0, 1.0, 0.5, 0.1, 0.25, 0.05, 0.01}) {
    double c = std::round(a / s) * s;
    if (c > 0 && std::fabs(a - c) <= std::min(tol, 0.2 * s)) return std::copysign(std::round(c * 1e6) / 1e6, v);
  }
  return std::copysign(std::round(a * 100) / 100, v);
}

std::vector<Relation> findRelations(const Part& part, double angTol, double distTol) {
  std::vector<Relation> out;
  std::vector<const Feature*> s; for (auto& f : part.features) if (isSurface(f) && f.type != Type::Fillet) s.push_back(&f);
  if (distTol <= 0) distTol = std::max(0.05, part.tolerance);
  if (angTol <= 0) angTol = 1.5;
  const double exactEps = 1e-6;
  for (size_t i = 0; i < s.size(); i++) for (size_t j = i + 1; j < s.size(); j++) {
    const Feature &a = *s[i], &b = *s[j]; bool ra = isRound(a.type), rb = isRound(b.type);
    if ((ra || a.type == Type::Plane) && (rb || b.type == Type::Plane)) {
      double an = deg(std::acos(std::clamp(std::fabs(a.axis.dot(b.axis)), 0.0, 1.0)));
      bool par = an <= angTol;
      if (par) {
        Vec3d d = b.p - a.p;
        if (ra && rb) {
          double off = (d - a.axis * d.dot(a.axis)).norm();
          if (off <= distTol) out.push_back({RelType::Coaxial, a.id, b.id, off, 0});
          else out.push_back({RelType::Parallel, a.id, b.id, an, 0});
        } else if (!ra && !rb && a.axis.dot(b.axis) > 0 && std::fabs(d.dot(a.axis)) <= distTol) out.push_back({RelType::Coplanar, a.id, b.id, std::fabs(d.dot(a.axis)), 0});
        else if (ra == rb) out.push_back({RelType::Parallel, a.id, b.id, an, 0});
        else out.push_back({RelType::Perpendicular, a.id, b.id, 90 - an, 90});     // Achse senkrecht auf Ebene
      } else if (90 - an <= angTol) out.push_back({ra != rb ? RelType::Parallel : RelType::Perpendicular, a.id, b.id, ra != rb ? 90 - an : an, ra != rb ? 0.0 : 90.0});
      else if (!ra && !rb) {
        double t = std::round(an / 5) * 5; if (std::fabs(an - t) <= angTol && std::fabs(an - t) > exactEps && t > 0 && t < 90) out.push_back({RelType::AngleRound, a.id, b.id, an, t});
      }
    }
    if ((a.type == b.type) && (a.type == Type::Bore || a.type == Type::Shaft || a.type == Type::Sphere) && std::fabs(a.radius - b.radius) <= distTol)
      out.push_back({RelType::EqualRadius, a.id, b.id, std::fabs(a.radius - b.radius), 0});
  }
  // große Flächen zuerst
  auto w = [&](const Relation& r) { return std::min(part.find(r.a)->area, part.find(r.b)->area); };
  std::stable_sort(out.begin(), out.end(), [&](const Relation& x, const Relation& y) { return w(x) > w(y); });
  return out;
}
}  // namespace scany::cad
