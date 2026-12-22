// Zwei Marker-Wolken ohne Vorwissen zur Deckung bringen (Abstandsmuster).
#pragma once
#include "reg/registration.h"
namespace scany {
/// Liefert dst <- src. ok nur, wenn mindestens 3 gemeinsame, nicht auf einer Linie liegende Marker gefunden wurden.
/// fitness = Anteil gemeinsamer Marker, rmse in mm. ambiguous: eine deutlich andere Lage passt gleich gut.
struct MarkerMatch : RegResult { int common = 0; bool ambiguous = false; };
MarkerMatch matchMarkers(const std::vector<Vec3f>& src, const std::vector<Vec3f>& dst, float tol = 1.2f);
}  // namespace scany
