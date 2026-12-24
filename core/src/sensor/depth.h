// Tiefenbilder: Entpacken, Störzeilenfilter, Spiegeln, Ausreisserfilter, Pyramide, Normalen.
#pragma once
#include "base/types.h"
#include "sensor/camera.h"
#include "usb/uvc.h"
namespace scany {

/// MSB-zuerst gepackte 10-/14-Bit-Zeilen -> 16 Bit. flip = horizontal spiegeln.
void unpackY10(const uint8_t* src, int w, int h, ImageU16& out, bool flip);
void unpackY14(const uint8_t* src, int w, int h, ImageU16& out, bool flip);
/// Vom Scanner beschädigte Zeilen erkennen und (mit Rand) löschen. Rückgabe: gelöschte Zeilen.
int clearGarbledRows(ImageU16& raw, bool y14);
/// Chip-Tiefenbild dekodieren (Y10/Y14), Ergebnis Rohwerte zum DepthLaw von chipLaw().
int decodeChipDepth(const usb::Frame& f, ImageU16& raw, bool flip);
void flipGrey(const uint8_t* src, int w, int h, ImageU8& out, bool flip);
/// Wie flipGrey, zusätzlich um dy Zeilen verschoben: out(x, y) = src(x', y + dy); Zeilen ausserhalb werden 0.
void flipGreyShift(const uint8_t* src, int w, int h, ImageU8& out, bool flip, int dy);
/// Wie flipGreyShift, aber mit gebrochenem Zeilenversatz (zwischen den Zeilen linear gemischt).
void flipGreyShiftF(const uint8_t* src, int w, int h, ImageU8& out, bool flip, float dy);

struct DepthFilter { float zMin = 100, zMax = 1200; int minNeighbors = 4; int speckle = 60; };
/// Fliegende Pixel an Kanten, Einzelpunkte und kleine Flecken entfernen; ausserhalb des Bereichs -> 0.
void filterDepth(ImageU16& raw, const DepthLaw& law, const RigModel& m, const DepthFilter& f);

/// Verkleinertes Tiefenbild in mm (Mittel der gültigen Werte nahe am Median des Blocks). factor = 2, 4, 8 ...
void downsampleDepth(const ImageU16& raw, const DepthLaw& law, int factor, ImageF& out);
void halveDepth(const ImageF& in, ImageF& out);
/// Kantenerhaltende 3x3-Glättung in mm.
void smoothDepth(const ImageF& in, ImageF& out);
/// Normale je Pixel aus der Tiefe (zum Sensor zeigend), 0 wenn ungültig.
void depthNormals(const ImageF& z, const RigModel& m, Image<Vec3f>& n);
}  // namespace scany
