// Rechnet die Tiefe aus den Rohbildern eines Diagnosepakets nach (Entwicklungswerkzeug, kein Test).
// Aufruf: diag_stereo <Ordner> <Kennung> <Ausgabe> [dy=-1] [zMin=99] [zMax=400] [step=2] [Wiederholungen=1]
// Kennung: "aktuell", "nah_stereo" oder "fern_stereo". Schreibt <Ausgabe>.z (float32, mm, wie verglichen: seitenrichtig) und Kennzahlen.
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "base/log.h"
#include "sensor/camera.h"
#include "sensor/depth.h"
#include "sensor/stereo.h"
using namespace scany;

static std::vector<uint8_t> slurp(const std::string& p) {
  std::vector<uint8_t> b; FILE* f = fopen(p.c_str(), "rb"); if (!f) return b;
  fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET); b.resize(n); if (fread(b.data(), 1, n, f) != (size_t)n) b.clear(); fclose(f); return b;
}
int main(int argc, char** argv) {
  if (argc < 4) { fprintf(stderr, "diag_stereo <Ordner> <Kennung> <Ausgabe> [dy] [zMin] [zMax] [step] [n] [Fenster] [Schritte]\n"); return 2; }
  const std::string dir = argv[1], tag = argv[2], out = argv[3];
  const float dy = argc > 4 ? atof(argv[4]) : -1; const float zMin = argc > 5 ? atof(argv[5]) : 99, zMax = argc > 6 ? atof(argv[6]) : 400;
  const int step = argc > 7 ? atoi(argv[7]) : 2, reps = argc > 8 ? atoi(argv[8]) : 1;
  const std::string pre = tag == "aktuell" ? "" : tag + "_";
  usb::FactoryCalib fc;
  fc.depth = usb::parseDepthCalib(slurp(dir + "/" + pre + "list_4026.bin")); fc.cameras = usb::parseCameraParams(slurp(dir + "/" + pre + "list_4027.bin")); fc.profiles = usb::parseD2C(slurp(dir + "/" + pre + "list_4024.bin"));
  auto A = slurp(dir + "/" + tag + "_strom3_GREY_1280x800.raw"), B = slurp(dir + "/" + tag + "_strom1_GREY_1280x800.raw");
  const int w = 1280, h = 800;
  if (A.size() < (size_t)w * h || B.size() < (size_t)w * h || fc.depth.empty()) { fprintf(stderr, "Dateien fehlen\n"); return 1; }
  RigModel rig = stereoRig(buildRig(fc, w, h, 1280, 720, true));
  ImageU8 a8, b8; flipGrey(A.data(), w, h, a8, true); flipGreyShiftF(B.data(), w, h, b8, true, dy);
  StereoMatcher mt; StereoOptions o; o.zMin = zMin; o.zMax = zMax; o.step = step; ImageU16 d;
  if (argc > 9) o.window = atoi(argv[9]);
  if (argc > 10) o.iterations = atoi(argv[10]);
  double best = 1e9, first = 0;
  float stage[5]{};
  for (int i = 0; i < reps; i++) { double t0 = usb::nowSec(); mt.compute(a8, b8, rig, o, d); double ms = (usb::nowSec() - t0) * 1e3; if (!i) first = ms; if (ms < best) { best = ms; for (int k = 0; k < 5; k++) stage[k] = mt.stageMs()[k]; } }
  printf("Stufen (bestes Bild): vorbereiten %.1f, Suche %.1f, Prüfung %.1f, grob %.1f, fein %.1f ms\n", stage[0], stage[1], stage[2], stage[3], stage[4]);
  auto law = stereoLaw(rig);
  std::vector<float> z((size_t)d.w * d.h); long n = 0; double sum = 0;
  for (int y = 0; y < d.h; y++) for (int x = 0; x < d.w; x++) { float v = law.z(d.at(x, y)); z[(size_t)y * d.w + x] = v; if (v > 0) { n++; sum += v; } }
  FILE* f = fopen((out + ".z").c_str(), "wb"); fwrite(z.data(), 4, z.size(), f); fclose(f);
  printf("%s dy %.2f: %dx%d, gültig %ld (%.1f %%), z im Mittel %.1f mm, erstes Bild %.0f ms, bestes %.0f ms, Güte %.3f\n", tag.c_str(), dy, d.w, d.h, n, 100. * n / z.size(), n ? sum / n : 0, first, best, mt.meanScore());
  return 0;
}
