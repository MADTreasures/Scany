#include "sensor/camera.h"

#include <cmath>

#include "base/json.h"
#include "base/log.h"
#include "base/parallel.h"
#include "io/mesh_io.h"
#include <algorithm>

namespace scany {

RigModel RigModel::scaled(float s) const {
  RigModel m = *this;
  m.w = (int)std::lround(w * s); m.h = (int)std::lround(h * s);
  m.fx = fx * s; m.fy = fy * s;
  m.cx = (cx + 0.5f) * s - 0.5f; m.cy = (cy + 0.5f) * s - 0.5f;
  return m;
}
bool RigModel::colorPixel(const Vec3f& p, float& u, float& v) const {
  Vec3f c = R * p + T;
  if (c.z() < 1) return false;
  float x = c.x() / c.z(), y = c.y() / c.z(), r2 = x * x + y * y;
  float rad = (1 + r2 * (cd[0] + r2 * (cd[1] + r2 * cd[2]))) / (1 + r2 * (cd[3] + r2 * (cd[4] + r2 * cd[5])));
  float xd = x * rad + 2 * cd[6] * x * y + cd[7] * (r2 + 2 * x * x), yd = y * rad + cd[6] * (r2 + 2 * y * y) + 2 * cd[7] * x * y;
  u = xd * cfx + ccx; v = yd * cfy + ccy;
  return u >= 0 && v >= 0 && u <= cw - 1 && v <= ch - 1;
}

namespace {
/// Kameradatensatz der aktiven Betriebsart. Geräte mit zwei Messbereichen (Otter) haben je Bereich ein eigenes Kamerapaar und
/// führen alle Sätze in derselben Liste; welcher gilt, sagen die Brennweite des Tiefengesetzes (gehört zur aktiven Betriebsart)
/// und der Verweis im Farbprofil. Ein Satz mit der falschen Brennweite verzerrt jede Messung.
int pickRecord(const usb::FactoryCalib& f, int dw, int dh, int profileRecord) {
  const float focal = f.depth.empty() ? 0 : f.depth[0].focal;
  int best = -1; float bestCost = 1e9f;
  for (int i = 0; i < (int)f.cameras.size(); i++) {
    const auto& d = f.cameras[i].depth;
    if (!(d.w > 0 && d.h > 0 && d.fx > 50)) continue;
    float cost = d.w == dw && d.h == dh ? 0.f : std::abs(d.w * dh - d.h * dw) < d.w ? 0.5f : 5.f;
    if (focal > 50) { float e = std::min(std::fabs(d.fx / focal - 1), std::fabs(d.fx / (focal * d.w / 1280.f) - 1)); cost += e > 0.02f ? 10.f + e : e; }
    if (i == profileRecord) cost -= 1e-4f;        // gleichwertige Sätze: den vom Farbprofil genannten nehmen
    if (cost < bestCost) { bestCost = cost; best = i; }
  }
  return best;
}
}  // namespace

RigModel buildRig(const usb::FactoryCalib& f, int dw, int dh, int colW, int colH, bool natural) {
  if (f.cameras.empty()) throw Error("Werkskalibrierung des Scanners konnte nicht gelesen werden");
  // Farbprofil für die verwendeten Bildgrössen (nennt Massstab, Zuschnitt und den Kameradatensatz)
  const usb::D2CProfile* prof = nullptr;
  if (colW > 0 && colH > 0) {
    for (auto& p : f.profiles) if (p.cw == colW && p.ch == colH && p.dw == dw && p.dh == dh && p.record < (int)f.cameras.size()) { prof = &p; break; }
    if (!prof) for (auto& p : f.profiles) if (p.cw == colW && p.ch == colH && p.record < (int)f.cameras.size() && f.cameras[p.record].depth.w == p.dw) { prof = &p; break; }
  }
  int ri = pickRecord(f, dw, dh, prof ? prof->record : -1);
  if (ri < 0) ri = 0;
  const usb::CameraParam* rec = &f.cameras[ri];
  auto& d = rec->depth;
  if (!(d.fx > 50 && d.fx < 10000 && d.w > 0)) throw Error("Werkskalibrierung ist unplausibel (Brennweite)");
  if (prof && prof->record != ri && std::fabs(f.cameras[prof->record].depth.fx / d.fx - 1) > 0.02f)
    LOGW("calib", "Farbprofil nennt Kamerasatz %d, zur Betriebsart passt Satz %d – verwende Satz %d", prof->record, ri, ri);
  float s = (float)dw / d.w;
  RigModel m;
  m.w = dw; m.h = dh;
  m.fx = d.fx * s; m.fy = d.fy * s;
  float cxf = (d.cx + .5f) * s - .5f;
  m.cy = (d.cy + .5f) * s - .5f;
  m.cx = natural ? dw - 1 - cxf : cxf;       // Werkssystem ist gegenüber dem Farbbild horizontal gespiegelt
  m.mirrored = natural;
  if (!f.depth.empty()) {
    auto& c = f.depth[0];
    m.baselineFocal = c.unit * c.baseline * c.focal;   // für die Kalibrierauflösung
    m.dispOffset = c.dispOffset;
    m.dispUnit = c.unit > 0.05f && c.unit < 4 ? c.unit : 1;
    if (!(m.baselineFocal > 100)) throw Error("Werkskalibrierung ist unplausibel (Tiefengesetz)");
  } else throw Error("Das Tiefengesetz des Scanners konnte nicht gelesen werden");
  m.source = "Werkskalibrierung";
  float rel = m.fx / f.depth[0].focal;
  m.dispScale = 1;
  for (float c : {1.f, 0.5f, 0.625f, 0.25f}) if (std::fabs(rel / c - 1) < 0.06f) m.dispScale = c;
  if (m.dispScale == 1 && std::fabs(rel - 1) >= 0.06f && dw < 1280) m.dispScale = dw / 1280.f;

  m.record = ri;
  if (colW > 0 && colH > 0) {
    const usb::CameraParam* cr = rec;         // Farb- und Tiefendaten müssen aus demselben Satz stammen (gemeinsame Lage R, T)
    float sc = 1, ox = 0, oy = 0;
    if (prof && prof->scale > 0.05f && prof->scale < 20) {
      // Massstab bezieht sich auf die Tiefengrösse des Profils; Farbdaten gelten für die Kalibriergrösse des Satzes
      sc = cr->color.w > 0 ? (float)colW / cr->color.w : 1;
      ox = (float)prof->crop[0]; oy = (float)prof->crop[1];
    } else {
      // Kein Profil: Bild mittig beschnitten und auf Breite skaliert annehmen
      sc = cr->color.w > 0 ? (float)colW / cr->color.w : 1;
      ox = 0; oy = (colH - cr->color.h * sc) * 0.5f;
      LOGW("calib", "Kein Farbprofil für %dx%d – Zuschnitt angenähert", colW, colH);
    }
    auto& c = cr->color;
    if (c.fx > 50) {
      m.hasColor = true;
      m.cw = colW; m.ch = colH;
      m.cfx = c.fx * sc; m.cfy = c.fy * sc;
      m.ccx = natural ? colW - 1 - (c.cx * sc + ox) : c.cx * sc + ox;
      m.ccy = c.cy * sc + oy;
      for (int i = 0; i < 8; i++) m.cd[i] = cr->cDist[i];
      Mat3f R;
      for (int i = 0; i < 9; i++) R(i / 3, i % 3) = cr->R[i];
      if (natural) {
        m.cd[7] = -m.cd[7];                  // Spiegelung kehrt p2 um
        Mat3f M = Vec3f(-1, 1, 1).asDiagonal();
        m.R = M * R * M;
        m.T = M * Vec3f(cr->T[0], cr->T[1], cr->T[2]);
      } else { m.R = R; m.T = Vec3f(cr->T[0], cr->T[1], cr->T[2]); m.colorFlip = true; }
      if (std::fabs(m.R.determinant() - 1) > 0.05f || m.T.norm() > 300) { LOGW("calib", "Farb-Extrinsik unplausibel -> Farbe aus"); m.hasColor = false; }
    }
  }
  LOGI("calib", "Modell (Satz %d): f %.1f c %.1f/%.1f, bf %.1f Versatz %.3f, Farbe %d f %.1f c %.1f/%.1f T %.1f %.1f %.1f", ri, m.fx, m.cx, m.cy, m.baselineFocal,
       m.dispOffset, m.hasColor, m.cfx, m.ccx, m.ccy, m.T.x(), m.T.y(), m.T.z());
  return m;
}

ImageU8 decodeColor(const RigModel& m, const uint8_t* jpeg, size_t n, int channels, int scaleDenom) {
  ImageU8 im = jpegDecode(jpeg, n, channels, scaleDenom);
  if (!m.colorFlip || im.empty()) return im;
  const int c = im.ch;
  parallelFor(im.h, 32, [&](size_t y) {
    uint8_t* r = im.row((int)y);
    for (int a = 0, b = im.w - 1; a < b; a++, b--) for (int k = 0; k < c; k++) std::swap(r[a * c + k], r[b * c + k]);
  });
  return im;
}

DepthLaw chipLaw(const RigModel& m, usb::Fmt fmt) {
  // Y10: z = 4*bf / (v + 4*off);  Y14: v10 = (v14 - 8)/16
  float a = 4 * m.baselineFocal, b = 4 * m.dispOffset;
  if (fmt == usb::Fmt::Y14 || fmt == usb::Fmt::Y16) return {16 * a, 16 * b - 8};
  return {a, b};
}
DepthLaw stereoLaw(const RigModel& m) { return {m.baselineFocal * kStereoFix, 0}; }   // Rohwert = wahre Disparität bf/z in Festkomma

/// Tiefengesetz für die beiden Infrarotbilder in voller Auflösung. Die Werksliste nennt die Basis in Einheiten von `unit` mm und
/// den Versatz in Pixeln der Breite 1280*unit (am Otter je nach Betriebsart 0,5 oder 1): Basis = unit*Wert, Versatz = Wert/unit.
/// Beispiel Fernbereich: 240,08 / 0,5 / 120 -> Basis 120,04 mm, Versatz 240 px. Die beiden Bildausschnitte liegen symmetrisch
/// zur Sensormitte, der Versatz ist deshalb das Doppelte des Abstands Hauptpunkt - Bildmitte; das dient hier als Gegenprobe.
RigModel stereoRig(const RigModel& m) {
  RigModel r = m;
  const float cxS = m.mirrored ? m.w - 1 - m.cx : m.cx, expect = 2 * (cxS - (m.w - 1) * 0.5f);
  float bf = m.baselineFocal * m.dispScale, off = m.dispOffset / m.dispUnit * m.dispScale;
  const char* how = "Basis und Versatz in Listeneinheiten";
  if (m.dispUnit != 1 && expect > 8) {
    // Manche Listen nennen Basis und Versatz schon in mm und vollen Pixeln, obwohl eine Einheit ungleich 1 eingetragen ist.
    // Welche Lesart gilt, entscheidet der Hauptpunkt.
    const float offRaw = m.dispOffset * m.dispScale;
    if (std::fabs(offRaw / expect - 1) < 0.12f && std::fabs(off / expect - 1) > 0.12f) { off = offRaw; bf /= m.dispUnit; how = "Basis und Versatz unmittelbar"; }
  }
  r.baselineFocal = bf; r.dispOffset = off; r.dispScale = 1; r.dispUnit = 1;
  if (expect > 8 && std::fabs(off / expect - 1) > 0.12f)
    LOGW("calib", "Versatz der Infrarotbilder laut Werksliste %.1f px, laut Hauptpunkt %.1f px – die Tiefe kann falsch skaliert sein", off, expect);
  else LOGI("calib", "Stereo: bf %.1f, Versatz %.1f px (%s; Gegenprobe über den Hauptpunkt: %.1f px)", bf, off, how, expect);
  return r;
}

void registerColor(const ImageF& z, const RigModel& m, const ImageU8& rgb, ImageU8& out, Image<Vec2f>* uv) {
  if (out.w != z.w || out.h != z.h || out.ch != 3) out = ImageU8(z.w, z.h, 3);
  if (uv && (uv->w != z.w || uv->h != z.h)) *uv = Image<Vec2f>(z.w, z.h, 1, Vec2f(-1, -1));
  const float s = m.cw > 0 ? (float)rgb.w / m.cw : 0;
  parallelFor(z.h, 8, [&](size_t yy) {
    int y = (int)yy;
    uint8_t* o = out.row(y);
    for (int x = 0; x < z.w; x++, o += 3) {
      o[0] = o[1] = o[2] = 0;
      if (uv) uv->at(x, y) = Vec2f(-1, -1);
      float d = z.at(x, y), u, v;
      if (d <= 0 || !m.hasColor || !m.colorPixel(m.backproject((float)x, (float)y, d), u, v)) continue;
      if (uv) uv->at(x, y) = Vec2f(u, v);
      float a = (u + .5f) * s - .5f, b = (v + .5f) * s - .5f;
      int i = std::clamp((int)std::floor(a), 0, rgb.w - 2), j = std::clamp((int)std::floor(b), 0, rgb.h - 2);
      float fa = std::clamp(a - i, 0.f, 1.f), fb = std::clamp(b - j, 0.f, 1.f);
      const uint8_t *p = rgb.row(j) + 3 * i, *q = p + 3 * rgb.w;
      for (int c = 0; c < 3; c++) o[c] = (uint8_t)std::max(1.f, (1 - fb) * ((1 - fa) * p[c] + fa * p[c + 3]) + fb * ((1 - fa) * q[c] + fa * q[c + 3]) + .5f);
    }
  });
}

std::string RigModel::toJson() const {
  Json j = Json::object();
  j["w"] = w; j["h"] = h; j["fx"] = fx; j["fy"] = fy; j["cx"] = cx; j["cy"] = cy;
  j["hasColor"] = hasColor; j["cw"] = cw; j["ch"] = ch; j["cfx"] = cfx; j["cfy"] = cfy; j["ccx"] = ccx; j["ccy"] = ccy;
  Json d = Json::array(), r = Json::array(), t = Json::array();
  for (float v : cd) d.push(v);
  for (int i = 0; i < 9; i++) r.push(R(i / 3, i % 3));
  for (int i = 0; i < 3; i++) t.push(T[i]);
  j["dist"] = d; j["R"] = r; j["T"] = t; j["bf"] = baselineFocal; j["dispOffset"] = dispOffset; j["source"] = source; j["mirrored"] = mirrored; j["record"] = record; j["colorFlip"] = colorFlip;
  return j.dump();
}
RigModel RigModel::fromJson(const std::string& s) {
  Json j = Json::parse(s);
  RigModel m;
  m.w = j["w"].i(); m.h = j["h"].i(); m.fx = j["fx"].f(); m.fy = j["fy"].f(); m.cx = j["cx"].f(); m.cy = j["cy"].f();
  m.hasColor = j["hasColor"].b(); m.cw = j["cw"].i(); m.ch = j["ch"].i();
  m.cfx = j["cfx"].f(); m.cfy = j["cfy"].f(); m.ccx = j["ccx"].f(); m.ccy = j["ccy"].f();
  for (int i = 0; i < 8; i++) m.cd[i] = j["dist"][i].f();
  for (int i = 0; i < 9; i++) m.R(i / 3, i % 3) = j["R"][i].f();
  for (int i = 0; i < 3; i++) m.T[i] = j["T"][i].f();
  m.baselineFocal = j["bf"].f(); m.dispOffset = j["dispOffset"].f(); m.source = j["source"].s(); m.mirrored = j["mirrored"].b(); m.record = j["record"].i(-1); m.colorFlip = j["colorFlip"].b();
  return m;
}
}  // namespace scany
