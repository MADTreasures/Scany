#include "sensor/camera.h"

#include <cmath>

#include "base/json.h"
#include "base/log.h"
#include "base/parallel.h"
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

RigModel buildRig(const usb::FactoryCalib& f, int dw, int dh, int colW, int colH) {
  if (f.cameras.empty()) throw Error("Werkskalibrierung des Scanners konnte nicht gelesen werden");
  // Satz mit passender Tiefengrösse, sonst gleiches Seitenverhältnis
  const usb::CameraParam* rec = nullptr;
  for (auto& c : f.cameras) if (c.depth.w == dw && c.depth.h == dh) { rec = &c; break; }
  if (!rec) for (auto& c : f.cameras) if (c.depth.w > 0 && std::abs(c.depth.w * dh - c.depth.h * dw) < c.depth.w) { rec = &c; break; }
  if (!rec) rec = &f.cameras[0];
  auto& d = rec->depth;
  if (!(d.fx > 50 && d.fx < 10000 && d.w > 0)) throw Error("Werkskalibrierung ist unplausibel (Brennweite)");
  float s = (float)dw / d.w;
  RigModel m;
  m.w = dw; m.h = dh;
  m.fx = d.fx * s; m.fy = d.fy * s;
  float cxf = (d.cx + .5f) * s - .5f;
  m.cy = (d.cy + .5f) * s - .5f;
  m.cx = dw - 1 - cxf;                       // Werkssystem ist horizontal gespiegelt
  if (!f.depth.empty()) {
    auto& c = f.depth[0];
    m.baselineFocal = c.unit * c.baseline * c.focal;   // für die Kalibrierauflösung
    m.dispOffset = c.dispOffset;
    if (!(m.baselineFocal > 100)) throw Error("Werkskalibrierung ist unplausibel (Tiefengesetz)");
  } else throw Error("Das Tiefengesetz des Scanners konnte nicht gelesen werden");
  m.source = "Werkskalibrierung";
  float rel = m.fx / f.depth[0].focal;
  m.dispScale = 1;
  for (float c : {1.f, 0.5f, 0.625f, 0.25f}) if (std::fabs(rel / c - 1) < 0.06f) m.dispScale = c;
  if (m.dispScale == 1 && std::fabs(rel - 1) >= 0.06f && dw < 1280) m.dispScale = dw / 1280.f;

  if (colW > 0 && colH > 0) {
    const usb::CameraParam* cr = nullptr;
    float sc = 1, ox = 0, oy = 0;
    for (auto& p : f.profiles)
      if (p.cw == colW && p.ch == colH && p.dw == d.w && p.dh == d.h && p.record < (int)f.cameras.size()) {
        cr = &f.cameras[p.record]; sc = p.scale; ox = p.crop[0]; oy = p.crop[1]; break;
      }
    if (!cr || !(sc > 0.05f && sc < 20)) {
      // Kein Profil: Bild mittig beschnitten und auf Breite skaliert annehmen
      cr = rec;
      sc = cr->color.w > 0 ? (float)colW / cr->color.w : 1;
      ox = 0; oy = (colH - cr->color.h * sc) * 0.5f;
      LOGW("calib", "Kein Farbprofil für %dx%d – Zuschnitt angenähert", colW, colH);
    }
    auto& c = cr->color;
    if (c.fx > 50) {
      m.hasColor = true;
      m.cw = colW; m.ch = colH;
      m.cfx = c.fx * sc; m.cfy = c.fy * sc;
      m.ccx = colW - 1 - (c.cx * sc + ox);
      m.ccy = c.cy * sc + oy;
      for (int i = 0; i < 8; i++) m.cd[i] = cr->cDist[i];
      m.cd[7] = -m.cd[7];                    // Spiegelung kehrt p2 um
      Mat3f R;
      for (int i = 0; i < 9; i++) R(i / 3, i % 3) = cr->R[i];
      Mat3f M = Vec3f(-1, 1, 1).asDiagonal();
      m.R = M * R * M;
      m.T = M * Vec3f(cr->T[0], cr->T[1], cr->T[2]);
      if (std::fabs(m.R.determinant() - 1) > 0.05f || m.T.norm() > 300) { LOGW("calib", "Farb-Extrinsik unplausibel -> Farbe aus"); m.hasColor = false; }
    }
  }
  LOGI("calib", "Modell: f %.1f c %.1f/%.1f, bf %.1f Versatz %.3f, Farbe %d f %.1f c %.1f/%.1f T %.1f %.1f %.1f", m.fx, m.cx, m.cy, m.baselineFocal,
       m.dispOffset, m.hasColor, m.cfx, m.ccx, m.ccy, m.T.x(), m.T.y(), m.T.z());
  return m;
}

DepthLaw chipLaw(const RigModel& m, usb::Fmt fmt) {
  // Y10: z = 4*bf / (v + 4*off);  Y14: v10 = (v14 - 8)/16
  float a = 4 * m.baselineFocal, b = 4 * m.dispOffset;
  if (fmt == usb::Fmt::Y14 || fmt == usb::Fmt::Y16) return {16 * a, 16 * b - 8};
  return {a, b};
}
DepthLaw stereoLaw(const RigModel& m) { return {m.baselineFocal * kStereoFix, m.dispOffset * kStereoFix}; }

RigModel stereoRig(const RigModel& m) { RigModel r = m; r.baselineFocal *= m.dispScale; r.dispOffset *= m.dispScale; r.dispScale = 1; return r; }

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
  j["dist"] = d; j["R"] = r; j["T"] = t; j["bf"] = baselineFocal; j["dispOffset"] = dispOffset; j["source"] = source; j["mirrored"] = mirrored;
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
  m.baselineFocal = j["bf"].f(); m.dispOffset = j["dispOffset"].f(); m.source = j["source"].s(); m.mirrored = j["mirrored"].b();
  return m;
}
}  // namespace scany
