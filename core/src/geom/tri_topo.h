// Veränderliche Dreiecks-Topologie (Eckentabelle) für Kantenoperationen. Voraussetzung: orientierte Mannigfaltigkeit.
#pragma once
#include "geom/mesh_ops.h"
#include "geom/topology.h"

namespace scany::topo {

class TriTopo {
 public:
  Mesh& m;
  std::vector<int> O;          // Gegen-Halbkante, -1 = Rand
  std::vector<int> VH;         // ausgehende Halbkante je Eckpunkt (bei Randpunkten die Rand-Halbkante), -1 = unbenutzt
  std::vector<uint8_t> dead;   // gelöschte Dreiecke
  size_t live = 0;

  explicit TriTopo(Mesh& mesh);  // repariert das Netz, falls es nicht mannigfaltig ist
  int from(int h) const { return m.F[h / 3][h % 3]; }
  int to(int h) const { return m.F[h / 3][(h + 1) % 3]; }
  int apex(int h) const { return m.F[h / 3][(h + 2) % 3]; }
  bool boundary(int v) const { return VH[v] < 0 || O[VH[v]] < 0; }
  /// fn(h) für jede ausgehende Halbkante h (= jedes Dreieck) um v
  template <class Fn>
  void faces(int v, Fn&& fn) const {
    int s = VH[v], h = s;
    if (s < 0) return;
    do { fn(h); h = O[prv(h)]; } while (h >= 0 && h != s);
  }
  template <class Fn>
  void neighbors(int v, Fn&& fn) const {
    int s = VH[v], h = s;
    if (s < 0) return;
    for (;;) {
      fn(to(h));
      int g = O[prv(h)];
      if (g < 0) { fn(apex(h)); break; }
      if (g == s) break;
      h = g;
    }
  }
  int valence(int v) const { int n = 0; neighbors(v, [&](int) { n++; }); return n; }
  bool connected(int a, int b) const { bool r = false; neighbors(a, [&](int v) { r |= v == b; }); return r; }
  bool linkOk(int h);            // Kante h darf zusammengezogen werden, ohne die Mannigfaltigkeit zu verletzen
  void collapse(int h);          // from(h) verschwindet, to(h) bleibt
  void flip(int h);              // Aufrufer prüft: keine Randkante, Gegenecken nicht verbunden
  int split(int h, const Vec3f& p);  // neuer Eckpunkt; C wird gemittelt, tag vererbt
  void finish();                 // gelöschte Dreiecke entfernen

 private:
  void link(int a, int b) { if (a >= 0) O[a] = b; if (b >= 0) O[b] = a; }
  void fix(int v, int h) {       // VH so drehen, dass Randpunkte auf die Rand-Halbkante zeigen
    int s = h;
    while (O[h] >= 0) { h = nxt(O[h]); if (h == s) break; }
    VH[v] = h;
  }
  std::vector<uint32_t> mark_;
  uint32_t stamp_ = 0;
};

/// Isotrope Neuvernetzung; auch von der Lochfüllung benutzt.
struct RemeshParams {
  std::vector<float> size;       // Zielkantenlänge je Eckpunkt (leer = L überall)
  float L = 1;
  int iterations = 5;
  bool lockBoundary = false;     // Rand unverändert lassen (Reihenfolge der Randpunkte bleibt erhalten)
  bool features = true;          // scharfe Kanten erhalten
  const MeshIndex* project = nullptr;
  size_t maxFaces = 6000000;
};
void remeshCore(Mesh& m, RemeshParams& rp, const Progress& p = {}, float p0 = 0, float p1 = 1);

}  // namespace scany::topo
