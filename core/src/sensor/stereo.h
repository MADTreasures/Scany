// Aktives Stereo: Disparität aus zwei rektifizierten IR-Bildern mit Punktmuster (ZNCC + Links/Rechts-Prüfung + Subpixel).
#pragma once
#include "sensor/camera.h"
#include "sensor/depth.h"
namespace scany {
struct StereoOptions { float zMin = 100, zMax = 1200; float minScore = 0.62f; float uniqueness = 0.02f; int window = 9 /*Verfeinerung*/;
  int step = 1;         // 1 = volle Auflösung, 2 = jedes zweite Pixel (Live-Betrieb); Modell dazu: strided()
  int iterations = 2;   // Subpixel-Verfeinerung
  bool usePrior = false; // ohne Wirkung (frühere Fassung): Der Suchbereich kommt jetzt aus der groben Suche im selben Bild
};
/// Kameramodell für jedes step-te Pixel.
RigModel strided(const RigModel& m, int step);
/// Ergebnis der Schnellprobe. Alle Anteile beziehen sich auf die kontrastreichen Prüfstellen (candidates).
struct StereoProbe {
  int candidates = 0, matched = 0;
  int decisive = 0;                      // Treffer, deren Disparität die Gegenrichtung nicht erklären könnte (D > 1,15·Versatz): nur nahe Objekte
  float coverage = 0;                    // matched / candidates
  float inRange = 0, tooNear = 0, tooFar = 0;   // Anteil der Treffer im Messbereich / davor / dahinter
  float zMedian = 0;                     // mm, Median der Treffer
  float rowOffset = 0, rowSpread = 0;    // Zeilenversatz des anderen Bildes in Pixeln (voll aufgelöst) und dessen Streuung; nur mit rows = true
  int rowSamples = 0;
};
/// Schnellprobe auf etwa 320 Pixel Breite: Findet sich das Punktmuster des Bezugsbildes im anderen Bild wieder?
/// Annahme wie beim StereoMatcher: Disparität = x(ref) - x(other) = bf/z - dispOffset. mirrored = true prüft dieselbe Beziehung für
/// horizontal gespiegelte Bilder (ohne sie zu kopieren). Der Suchbereich reicht über [zMin, zMax] hinaus (0,55·zMin bis unendlich),
/// damit „zu nah“ und „zu weit“ erkannt werden. rows = true misst zusätzlich den Zeilenversatz in voller Auflösung.
StereoProbe probeStereo(const ImageU8& ref, const ImageU8& other, const RigModel& m, float zMin, float zMax, bool mirrored, bool rows = false);

class StereoMatcher {
 public:
  /// ref/other: Rohbilder gleicher Grösse (Werkssystem). Disparität = x(ref) - x(other).
  /// out: wahre Disparität bf/z (gemessene plus dispOffset) als Festkomma (kStereoFix) im Referenzbild, 0 = ungültig; Gesetz: stereoLaw().
  void compute(const ImageU8& ref, const ImageU8& other, const RigModel& m, const StereoOptions& o, ImageU16& out);
  /// compute() = search() + refine(o.step). refine() darf mit denselben Bildern erneut und mit anderer Schrittweite aufgerufen
  /// werden (z. B. dichter für ein Schlüsselbild), solange kein neues search() dazwischen liegt.
  void search(const ImageU8& ref, const ImageU8& other, const RigModel& m, const StereoOptions& o);
  /// offset: Ausgabepunkt k liegt bei Vollbild-Pixel step*k + offset (Zeilen ebenso).
  void refine(const ImageU8& ref, const ImageU8& other, const RigModel& m, const StereoOptions& o, int step, ImageU16& out, int offset = 0);
  float coverage() const { return coverage_; }
  float meanScore() const { return meanScore_; }
  /// Zeitanteile des letzten Bildes in ms: Verkleinern+Statistik, Suche, Links/Rechts+Vorgabe, Verfeinerung grob, Verfeinerung fein
  const float* stageMs() const { return stageMs_; }
 private:
  ImageU8 a2_, b2_, a4_, b4_;                    // halbe und Viertel-Auflösung
  ImageF ia_, ib_, ia4_, ib4_;                   // 1/Standardabweichung
  Image<int32_t> sa_, sb_, sa4_, sb4_;
  ImageF best_, bestR_, best4_, bestR4_;
  Image<int32_t> disp_, dispR_, disp4_, dispR4_;
  ImageF full0_;
  bool searched_ = false;
  float coverage_ = 0, meanScore_ = 0;
  float stageMs_[5]{};
};
}  // namespace scany
