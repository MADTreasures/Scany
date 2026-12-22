// Marching-Cubes-Tabelle, beim Start aus der Würfelgeometrie erzeugt. Mehrdeutige Seiten werden einheitlich aufgelöst
// (innen liegende Ecken werden getrennt), dadurch passen Nachbarwürfel immer lückenlos zusammen.
#pragma once
#include <cstdint>
#include <cstring>
namespace scany {
struct McTable {
  // Ecke c: Bits x=1, y=2, z=4. Kante e = achse*4 + j; Startecke start[e] (Bit der Achse = 0)
  uint8_t start[12], axis[12];
  uint8_t n[256];         // Anzahl Dreiecke
  uint8_t tri[256][30];   // Kantenindizes
  McTable() {
    int ei[8][3];
    int e = 0;
    for (int a = 0; a < 3; a++) for (int c = 0; c < 8; c++) if (!(c >> a & 1)) { start[e] = (uint8_t)c; axis[e] = (uint8_t)a; ei[c][a] = e++; }
    auto edge = [&](int c0, int c1) { int d = c0 ^ c1, a = d == 1 ? 0 : d == 2 ? 1 : 2; return ei[c0 & c1][a]; };
    // Seitenflächen, Ecken von aussen gesehen gegen den Uhrzeigersinn
    static const int F[6][4] = {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}};
    for (int m = 0; m < 256; m++) {
      int next[12];
      memset(next, -1, sizeof next);
      for (auto& f : F) {
        for (int i = 0; i < 4; i++) {
          bool a = m >> f[i] & 1, b = m >> f[(i + 1) & 3] & 1;
          if (a || !b) continue;                       // Eintritt aussen -> innen
          int j = i + 1;
          while (m >> f[(j + 1) & 3] & 1) j++;          // Ende des Innenlaufs
          int in = edge(f[i], f[(i + 1) & 3]), out = edge(f[j & 3], f[(j + 1) & 3]);
          next[in] = out;
        }
      }
      int cnt = 0;
      bool used[12] = {};
      for (int s = 0; s < 12; s++) {
        if (next[s] < 0 || used[s]) continue;
        int loop[12], k = 0, c = s;
        while (c >= 0 && !used[c] && k < 12) { used[c] = true; loop[k++] = c; c = next[c]; }
        for (int i = 1; i + 1 < k; i++) { tri[m][cnt * 3] = (uint8_t)loop[0]; tri[m][cnt * 3 + 1] = (uint8_t)loop[i]; tri[m][cnt * 3 + 2] = (uint8_t)loop[i + 1]; cnt++; }
      }
      n[m] = (uint8_t)cnt;
    }
  }
  static const McTable& get() { static const McTable t; return t; }
};
}  // namespace scany
