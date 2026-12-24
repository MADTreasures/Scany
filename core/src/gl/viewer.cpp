#include "gl/viewer.h"

#include <zlib.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>

#include "base/log.h"
#include "base/parallel.h"
#include "gl/shaders.h"

namespace scany {
using Mat4 = Eigen::Matrix4f;
namespace {
constexpr float kFov = 0.56f;      // halber Winkel-Tangens-Basis: 32° vertikal
struct GV { float p[3]; int8_t n[4]; uint8_t c[4]; };
int8_t s8(float v) { return (int8_t)std::lround(std::clamp(v, -1.f, 1.f) * 127); }
Rgba colorOf(const std::string& s, Rgba def) {
  if (s.size() != 7 && s.size() != 9) return def;
  unsigned long v = strtoul(s.c_str() + 1, nullptr, 16);
  return {(uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v, (uint8_t)(s.size() == 9 ? v >> 24 : 255)};
}
Vec3f v3(const Json& j) { return {j[0].f(), j[1].f(), j[2].f()}; }
Rgba typeColor(cad::Type t) {
  switch (t) {
    case cad::Type::Bore: return {0x5A, 0xB0, 0xFF, 0}; case cad::Type::Shaft: return {0xB6, 0x8C, 0xFF, 0}; case cad::Type::Plane: return {0x6F, 0xD0, 0x8C, 0};
    case cad::Type::Sphere: return {0xFF, 0x8F, 0xB1, 0}; case cad::Type::Cone: return {0xFF, 0xB5, 0x45, 0}; case cad::Type::Fillet: return {0x4F, 0xD6, 0xD0, 0};
    case cad::Type::Freeform: return {0x7C, 0x88, 0x96, 0}; default: return {0xEA, 0xF0, 0xF6, 0};
  }
}
bool writePng(const std::string& path, const uint8_t* rgba, int w, int h) {   // unterste Zeile zuerst
  std::vector<uint8_t> raw; raw.reserve((size_t)(w * 3 + 1) * h);
  for (int y = h - 1; y >= 0; y--) { raw.push_back(0); for (int x = 0; x < w; x++) { const uint8_t* p = rgba + ((size_t)y * w + x) * 4; raw.insert(raw.end(), p, p + 3); } }
  uLongf n = compressBound(raw.size());
  std::vector<uint8_t> z(n);
  if (compress2(z.data(), &n, raw.data(), raw.size(), 4) != Z_OK) return false;
  FILE* f = fopen((path + ".tmp").c_str(), "wb");
  if (!f) return false;
  auto be = [](uint8_t* p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; };
  auto chunk = [&](const char* t, const uint8_t* d, uint32_t k) { uint8_t b[4]; be(b, k); fwrite(b, 1, 4, f); fwrite(t, 1, 4, f); if (k) fwrite(d, 1, k, f); uLong c = crc32(0, (const Bytef*)t, 4); if (k) c = crc32(c, d, k); be(b, (uint32_t)c); fwrite(b, 1, 4, f); };
  const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 13, 10, 26, 10};
  fwrite(sig, 1, 8, f);
  uint8_t ih[13] = {}; be(ih, w); be(ih + 4, h); ih[8] = 8; ih[9] = 2;
  chunk("IHDR", ih, 13); chunk("IDAT", z.data(), (uint32_t)n); chunk("IEND", nullptr, 0);
  bool ok = !ferror(f);
  ok = fclose(f) == 0 && ok;
  return ok && rename((path + ".tmp").c_str(), path.c_str()) == 0;
}
double now() { return usb::nowSec(); }
}  // namespace

GLint Viewer::Prog::operator[](const char* n) { auto it = u.find(n); if (it == u.end()) it = u.emplace(n, glGetUniformLocation(id, n)).first; return it->second; }
GLuint Viewer::build(const char* vs, const char* fs) {
  GLuint p = glCreateProgram();
  for (int i = 0; i < 2; i++) {
    GLuint s = glCreateShader(i ? GL_FRAGMENT_SHADER : GL_VERTEX_SHADER);
    const char* src = i ? fs : vs;
    glShaderSource(s, 1, &src, nullptr); glCompileShader(s);
    GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char b[2000]; glGetShaderInfoLog(s, sizeof b, nullptr, b); LOGE("gl", "Shader: %s", b); }
    glAttachShader(p, s); glDeleteShader(s);
  }
  glLinkProgram(p);
  GLint ok = 0; glGetProgramiv(p, GL_LINK_STATUS, &ok);
  if (!ok) { char b[2000]; glGetProgramInfoLog(p, sizeof b, nullptr, b); LOGE("gl", "Programm: %s", b); }
  return p;
}

void Viewer::init() {
  std::lock_guard<std::mutex> l(mu_);
  meshes_.clear(); clouds_.clear(); chunks_.clear(); liveVer_ = 0; liveEpoch_ = 0; frNo_ = 0; frN_ = 0; featPart_.reset(); featHl_ = 0;
  pMesh_ = {build(kMeshVs, kMeshFs), {}}; pPoint_ = {build(kPointVs, kPointFs), {}}; pLine_ = {build(kLineVs, kLineFs), {}}; pBg_ = {build(kBgVs, kBgFs), {}}; pDot_ = {build(kDotVs, kDotFs), {}};
  glGenVertexArrays(1, &lineVao_); glGenBuffers(1, &lineVb_); glGenVertexArrays(1, &dotVao_); glGenBuffers(1, &dotVb_); glGenVertexArrays(1, &bgVao_);
  glGenVertexArrays(1, &frVao_); glGenBuffers(1, &frVb_);
  glBindVertexArray(frVao_); glBindBuffer(GL_ARRAY_BUFFER, frVb_);
  glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LiveVertex), (void*)0);
  glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(LiveVertex), (void*)offsetof(LiveVertex, c));
  glBindVertexArray(0);
  glGenTextures(1, &featTex_); glBindTexture(GL_TEXTURE_2D, featTex_);
  uint32_t zero = 0; glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, &zero);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  ready_ = true;
  LOGI("gl", "%s, %s", (const char*)glGetString(GL_RENDERER), (const char*)glGetString(GL_VERSION));
}
void Viewer::resize(int w, int h) { std::lock_guard<std::mutex> l(mu_); w = std::max(1, w); h = std::max(1, h); const bool n = w != w_ || h != h_; w_ = w; h_ = h; if (n) refit(); }
void Viewer::refit() {
  if (!fitted_ || scan_) return;
  BBox b = bounds(); if (!b.valid()) return;
  const float d = fitDist(b); cam_.dist = d; if (animDur_ > 0) to_.dist = d;
}

void Viewer::freeMesh(GpuMesh& g) {
  glDeleteVertexArrays(1, &g.vao);
  GLuint b[] = {g.vb, g.va, g.vd, g.vu, g.ib, g.lb}; glDeleteBuffers(6, b);
  if (g.tex) glDeleteTextures(1, &g.tex);
}
Viewer::GpuMesh& Viewer::gpu(const DocState& s, const MeshPtr& mp, bool attrs) {
  GpuMesh& g = meshes_[mp.get()];
  g.used = true;
  const Mesh& m = *mp;
  SelPtr sel = attrs && s.sel && s.sel->size() == m.F.size() ? s.sel : nullptr;
  PartPtr part = attrs && s.part && m.tag.size() == m.F.size() ? s.part : nullptr;
  auto dev = attrs && s.dev && s.dev->size() == m.V.size() ? s.dev : nullptr;
  if (g.vao && g.sel == sel && g.part == part && g.dev == dev) return g;
  GLuint keepTex = g.tex; g.tex = 0;
  if (g.vao) freeMesh(g);
  g = GpuMesh(); g.used = true; g.mesh = mp; g.sel = sel; g.part = part; g.dev = dev; g.tex = keepTex;
  const bool uv = m.texture && !m.texture->empty() && m.UV.size() == m.F.size() * 3;
  const size_t nv = m.V.size(), nf = m.F.size();
  std::vector<int> src; std::vector<uint32_t> idx(nf * 3), at; std::vector<Vec2f> uvs;
  if (!part && !sel && !uv) memcpy(idx.data(), m.F.data(), nf * 12);
  else {
    // Eckpunkte nur dort verdoppeln, wo Merkmal, Auswahl oder Textur wechseln
    std::vector<int> first(nv, -1), next; src.reserve(nv + nv / 8); at.reserve(src.capacity()); next.reserve(src.capacity());
    for (size_t f = 0; f < nf; f++) {
      uint32_t id = part ? (uint32_t)std::clamp(m.tag[f] + 1, 0, 65535) : 0, a = (id & 255) | (id >> 8) << 8 | (sel && (*sel)[f] ? 1u << 16 : 0);
      for (int k = 0; k < 3; k++) {
        int v = m.F[f][k], i = first[v];
        const Vec2f t = uv ? m.UV[f * 3 + k] : Vec2f(0, 0);
        while (i >= 0 && !(at[i] == a && (!uv || uvs[i] == t))) i = next[i];
        if (i < 0) { i = (int)src.size(); src.push_back(v); at.push_back(a); next.push_back(first[v]); first[v] = i; if (uv) uvs.push_back(t); }
        idx[f * 3 + k] = (uint32_t)i;
      }
    }
  }
  const size_t n = src.empty() ? nv : src.size();
  std::vector<GV> vb(n);
  g.hasColor = m.C.size() == nv;
  const bool nn = m.N.size() == nv;
  parallelFor(n, 4096, [&](size_t i) {
    int v = src.empty() ? (int)i : src[i]; GV& q = vb[i];
    for (int k = 0; k < 3; k++) { q.p[k] = m.V[v][k]; q.n[k] = nn ? s8(m.N[v][k]) : 0; }
    q.n[3] = 0; if (g.hasColor) memcpy(q.c, m.C[v].data(), 4); else memset(q.c, 200, 4);
  });
  glGenVertexArrays(1, &g.vao); glBindVertexArray(g.vao);
  glGenBuffers(1, &g.vb); glBindBuffer(GL_ARRAY_BUFFER, g.vb); glBufferData(GL_ARRAY_BUFFER, n * sizeof(GV), vb.data(), GL_STATIC_DRAW);
  glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GV), (void*)0);
  glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_BYTE, GL_TRUE, sizeof(GV), (void*)12);
  glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(GV), (void*)16);
  if (!at.empty()) { glGenBuffers(1, &g.va); glBindBuffer(GL_ARRAY_BUFFER, g.va); glBufferData(GL_ARRAY_BUFFER, n * 4, at.data(), GL_STATIC_DRAW); glEnableVertexAttribArray(3); glVertexAttribIPointer(3, 4, GL_UNSIGNED_BYTE, 4, (void*)0); }
  if (dev) { std::vector<float> d(n); for (size_t i = 0; i < n; i++) { float v = (*dev)[src.empty() ? i : src[i]]; d[i] = std::isfinite(v) ? v : 1e9f; } glGenBuffers(1, &g.vd); glBindBuffer(GL_ARRAY_BUFFER, g.vd); glBufferData(GL_ARRAY_BUFFER, n * 4, d.data(), GL_STATIC_DRAW); glEnableVertexAttribArray(4); glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, 4, (void*)0); }
  if (uv) {
    glGenBuffers(1, &g.vu); glBindBuffer(GL_ARRAY_BUFFER, g.vu); glBufferData(GL_ARRAY_BUFFER, n * 8, uvs.data(), GL_STATIC_DRAW); glEnableVertexAttribArray(5); glVertexAttribPointer(5, 2, GL_FLOAT, GL_FALSE, 8, (void*)0);
    if (!g.tex) {
      const ImageU8& t = *m.texture; GLint mx = 4096; glGetIntegerv(GL_MAX_TEXTURE_SIZE, &mx);
      int d = 1; while (t.w / d > mx || t.h / d > mx) d *= 2;
      ImageU8 flip(t.w / d, t.h / d, 3);        // OBJ-Ursprung unten links
      parallelFor(flip.h, 32, [&](size_t y) { const uint8_t* s = t.row(t.h - 1 - (int)y * d); uint8_t* o = flip.row((int)y); for (int x = 0; x < flip.w; x++) memcpy(o + 3 * x, s + 3 * x * d, 3); });
      glGenTextures(1, &g.tex); glBindTexture(GL_TEXTURE_2D, g.tex); glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
      glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, flip.w, flip.h, 0, GL_RGB, GL_UNSIGNED_BYTE, flip.px.data()); glGenerateMipmap(GL_TEXTURE_2D);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }
  }
  glGenBuffers(1, &g.ib); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.ib); glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size() * 4, idx.data(), GL_STATIC_DRAW);
  g.n = (GLsizei)idx.size();
  glBindVertexArray(0);
  return g;
}
Viewer::GpuCloud& Viewer::gpuCloud(const DocState& s) {
  GpuCloud& g = clouds_[s.cloud.get()];
  g.used = true;
  const PointCloud& c = *s.cloud;
  SelPtr sel = s.sel && !s.mesh && s.sel->size() == c.size() ? s.sel : nullptr;
  if (g.vao && g.sel == sel) return g;
  if (!g.vao) {
    std::vector<GV> vb(c.size());
    g.cloud = s.cloud; g.hasColor = c.C.size() == c.size();
    bool nn = c.N.size() == c.size();
    parallelFor(c.size(), 4096, [&](size_t i) { GV& q = vb[i]; for (int k = 0; k < 3; k++) { q.p[k] = c.P[i][k]; q.n[k] = nn ? s8(c.N[i][k]) : 0; } q.n[3] = 0; if (g.hasColor) memcpy(q.c, c.C[i].data(), 4); else memset(q.c, 200, 4); });
    glGenVertexArrays(1, &g.vao); glBindVertexArray(g.vao);
    glGenBuffers(1, &g.vb); glBindBuffer(GL_ARRAY_BUFFER, g.vb); glBufferData(GL_ARRAY_BUFFER, vb.size() * sizeof(GV), vb.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GV), (void*)0);
    glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_BYTE, GL_TRUE, sizeof(GV), (void*)12);
    glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(GV), (void*)16);
    g.n = (GLsizei)c.size();
  }
  g.sel = sel;
  glBindVertexArray(g.vao);
  if (g.va) { glDeleteBuffers(1, &g.va); g.va = 0; glDisableVertexAttribArray(3); }
  if (sel) { std::vector<uint32_t> a(c.size()); for (size_t i = 0; i < a.size(); i++) a[i] = (*sel)[i] ? 1u << 16 : 0; glGenBuffers(1, &g.va); glBindBuffer(GL_ARRAY_BUFFER, g.va); glBufferData(GL_ARRAY_BUFFER, a.size() * 4, a.data(), GL_STATIC_DRAW); glEnableVertexAttribArray(3); glVertexAttribIPointer(3, 4, GL_UNSIGNED_BYTE, 4, (void*)0); }
  glBindVertexArray(0);
  return g;
}
void Viewer::updateFeatureTexture(const PartPtr& p) {
  if (featPart_ == p && featHl_ == hlVersion_) return;
  featPart_ = p; featHl_ = hlVersion_;
  int mx = 0;
  if (p) for (auto& f : p->features) mx = std::max(mx, f.id + 1);
  mx = std::min(mx, 65535);
  int h = mx / 256 + 1;
  std::vector<Rgba> px((size_t)h * 256, typeColor(cad::Type::Freeform));
  if (p) for (auto& f : p->features) if (f.id >= 0 && f.id + 1 <= mx) {
    Rgba c = typeColor(f.type);
    // gleiche Formen leicht unterschiedlich hell, damit Nachbarn unterscheidbar bleiben
    float k = 0.88f + 0.06f * (f.id * 7 % 5);
    for (int i = 0; i < 3; i++) c[i] = (uint8_t)std::min(255.f, c[i] * k);
    bool hl = std::find(highlight_.begin(), highlight_.end(), f.id) != highlight_.end();
    // Kurvenmerkmale (Kreis, Kante …) heben ihre Trägerflächen nicht hervor – die App zeichnet sie als Hilfsgeometrie
    c[3] = hl ? 255 : 0;
    px[f.id + 1] = c;
  }
  glBindTexture(GL_TEXTURE_2D, featTex_); glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 256, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
}

// ---- Kamera ---------------------------------------------------------------------------------------
Mat4 Viewer::viewM(const Camera& c) const {
  Mat4 V = Mat4::Identity();
  V.topLeftCorner<3, 3>() = c.q.toRotationMatrix();
  V.topRightCorner<3, 1>() = -(c.q * c.target) + Vec3f(0, 0, -c.dist);
  return V;
}
Mat4 Viewer::projM(const Camera& c, float asp, float r) const {
  float n = std::max(c.dist * 0.02f, c.dist - r * 1.6f), f = c.dist + r * 2.5f + 10, t = std::tan(kFov / 2);
  if (asp < 1) t /= std::sqrt(asp) ;                 // Hochformat: etwas weiterer Winkel
  Mat4 P = Mat4::Zero();
  if (st_.ortho) { float h = c.dist * t; n = c.dist - r * 2.5f; P(0, 0) = 1 / (h * asp); P(1, 1) = 1 / h; P(2, 2) = -2 / (f - n); P(2, 3) = -(f + n) / (f - n); P(3, 3) = 1; }
  else { P(0, 0) = 1 / (t * asp); P(1, 1) = 1 / t; P(2, 2) = -(f + n) / (f - n); P(2, 3) = -2 * f * n / (f - n); P(3, 2) = -1; }
  // Bildmitte in den Bereich verschieben, den die Bedienleisten frei lassen
  if (!shot_ && h_ > 0) P.row(1) -= std::clamp((insTop_ - insBottom_) / h_, -0.6f, 0.6f) * P.row(3);
  return P;
}
float Viewer::fitDist(const BBox& b) const {
  const float asp = (float)w_ / std::max(1, h_); float t = std::tan(kFov / 2); if (asp < 1) t /= std::sqrt(asp);
  const float free = std::clamp(1 - (insTop_ + insBottom_) / std::max(1, h_), 0.25f, 1.f);
  return std::max(5.f, b.diag() * 0.5f) / std::sin(std::atan(t * std::min(free, asp))) * 0.93f;
}
BBox Viewer::boxOf(const std::shared_ptr<const void>& key, const std::vector<Vec3f>& P) const {
  for (auto i = boxes_.begin(); i != boxes_.end();) { if (i->key.expired()) i = boxes_.erase(i); else { if (i->p == key.get()) return i->b; ++i; } }
  boxes_.push_back({key, key.get(), bboxOf(P)});
  return boxes_.back().b;
}
BBox Viewer::bounds() const {
  BBox b;
  for (auto& it : items_) {
    if (!it.visible || !it.doc) continue;
    DocState s = it.doc->state();
    BBox o;
    if (s.mesh && !(st_.points && s.cloud)) o = boxOf(s.mesh, s.mesh->V); else if (s.cloud) o = boxOf(s.cloud, s.cloud->P);
    if (!o.valid()) continue;
    for (int k = 0; k < 8; k++) b.add(it.pose * Vec3f(k & 1 ? o.hi.x() : o.lo.x(), k & 2 ? o.hi.y() : o.lo.y(), k & 4 ? o.hi.z() : o.lo.z()));
  }
  if (scan_) { BBox o = scan_->liveMesh().bounds(); if (o.valid()) { b.add(o.lo); b.add(o.hi); } else if (lv_.active) { b.add(Vec3f(-90, -60, -60)); b.add(Vec3f(90, 60, 60)); } }
  return b;
}
char Viewer::upAxis() const { for (auto& i : items_) if (i.doc && i.active) return i.doc->state().up; for (auto& i : items_) if (i.doc) return i.doc->state().up; return 'y'; }
void Viewer::animateTo(const Camera& c, float sec) { from_ = cam_; to_ = c; animT0_ = now(); animDur_ = sec; if (sec <= 0) { cam_ = c; animDur_ = 0; } }
void Viewer::ray(float x, float y, Vec3f& o, Vec3f& d) const {
  BBox b = bounds();
  float r = b.valid() ? std::max(10.f, b.diag() / 2) + (b.center() - cam_.target).norm() : 200;
  Mat4 I = (projM(cam_, (float)w_ / h_, r) * viewM(cam_)).inverse();
  float nx = 2 * x / w_ - 1, ny = 1 - 2 * y / h_;
  Eigen::Vector4f a = I * Eigen::Vector4f(nx, ny, -1, 1), e = I * Eigen::Vector4f(nx, ny, 1, 1);
  o = a.head<3>() / a.w();
  d = (e.head<3>() / e.w() - o).normalized();
}
void Viewer::gesture(int type, float dx, float dy, float scale, float fx, float fy) {
  std::lock_guard<std::mutex> l(mu_);
  animDur_ = 0; autoFit_ = false;
  if (follow_) { follow_ = false; }
  if (type == 0) {
    const float k = 3.6f / std::min(w_, h_);
    Vec3f up = upAxis() == 'z' ? Vec3f::UnitZ() : Vec3f::UnitY();
    // Neigung auf ±89° begrenzen, damit oben oben bleibt
    Vec3f vz = cam_.q.conjugate() * Vec3f::UnitZ();          // Richtung zum Betrachter
    float el = std::asin(std::clamp(vz.dot(up), -1.f, 1.f)), ne = std::clamp(el + dy * k, -1.553f, 1.553f);
    if ((cam_.q * up).y() < 0) ne = el;                      // Kamera steht kopf (nach Folgen des Scanners)
    cam_.q = Eigen::AngleAxisf(ne - el, Vec3f::UnitX()) * cam_.q * Eigen::AngleAxisf(dx * k, up);
    // langsam aufrichten
    Vec3f u = cam_.q * up; float roll = std::atan2(u.x(), u.y());
    if (std::fabs(ne) < 1.5f) cam_.q = Eigen::AngleAxisf(roll * 0.25f, Vec3f::UnitZ()) * cam_.q;
    cam_.q.normalize();
  } else {
    fitted_ = false;
    float t = std::tan(kFov / 2), asp = (float)w_ / h_; if (asp < 1) t /= std::sqrt(asp);
    float px = 2 * cam_.dist * t / h_;                       // mm je Pixel in der Zielebene
    Vec3f right = cam_.q.conjugate() * Vec3f::UnitX(), upv = cam_.q.conjugate() * Vec3f::UnitY();
    cam_.target -= (right * dx - upv * dy) * px;
    if (scale > 0.01f && scale != 1) {                       // zum Mittelpunkt der Finger zoomen
      float nd = std::clamp(cam_.dist / scale, 2.f, 20000.f), k = 1 - nd / cam_.dist;
      cam_.target += (right * (fx - w_ / 2.f) - upv * (fy - (h_ + insTop_ - insBottom_) / 2.f)) * px * k;
      cam_.dist = nd;
    }
  }
}

// ---- Zeichnen ---------------------------------------------------------------------------------------
void Viewer::drawMesh(GpuMesh& g, const Eigen::Affine3f& pose, const Style& st, const std::string& mode, Vec3f base, float alpha, const PartPtr& part) {
  updateFeatureTexture(part);
  glUseProgram(pMesh_.id);
  Mat4 M = pose.matrix();
  glUniformMatrix4fv(pMesh_["uM"], 1, GL_FALSE, M.data()); glUniformMatrix4fv(pMesh_["uV"], 1, GL_FALSE, V_.data()); glUniformMatrix4fv(pMesh_["uPr"], 1, GL_FALSE, P_.data());
  int md = mode == "color" ? 1 : mode == "features" && part ? 2 : mode == "heatmap" && g.dev ? 3 : mode == "xray" ? 4 : 0;
  glUniform1i(pMesh_["uMode"], md); glUniform3fv(pMesh_["uBase"], 1, base.data()); glUniform1f(pMesh_["uAlpha"], alpha); glUniform1f(pMesh_["uHeat"], std::max(1e-4f, st.heat));
  glUniform1i(pMesh_["uTex"], g.tex != 0); glUniform1i(pMesh_["uHasC"], g.hasColor); glUniform1i(pMesh_["uOrtho"], st.ortho); glUniform1i(pMesh_["uClip"], clip_); glUniform4f(pMesh_["uPlane"], clipN_.x(), clipN_.y(), clipN_.z(), clipD_);
  glUniform1i(pMesh_["uT"], 0); glUniform1i(pMesh_["uFeat"], 1);
  glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, featTex_); glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, g.tex);
  glBindVertexArray(g.vao);
  if (!g.va) glVertexAttribI4ui(3, 0, 0, 0, 0);
  if (md == 4) { glDepthMask(GL_FALSE); glDisable(GL_DEPTH_TEST); glBlendFunc(GL_SRC_ALPHA, GL_ONE); }
  bool wire = st.wire && md != 4 && alpha > 0.99f;
  if (wire) { glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(1, 1); }
  glDrawElements(GL_TRIANGLES, g.n, GL_UNSIGNED_INT, nullptr);
  if (md == 4) { glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA); }
  if (wire) {
    glDisable(GL_POLYGON_OFFSET_FILL);
    if (!g.lb && g.n / 3 <= 1500000) {
      std::vector<uint32_t> idx(g.n), e; e.reserve(g.n);
      const Mesh& m = *g.mesh;
      if (!g.va && !g.vu) { for (auto& f : m.F) for (int k = 0; k < 3; k++) { uint32_t a = f[k], b = f[(k + 1) % 3]; if (a < b) { e.push_back(a); e.push_back(b); } } }
      else { glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.ib); if (void* p = glMapBufferRange(GL_ELEMENT_ARRAY_BUFFER, 0, (GLsizeiptr)g.n * 4, GL_MAP_READ_BIT)) { memcpy(idx.data(), p, (size_t)g.n * 4); glUnmapBuffer(GL_ELEMENT_ARRAY_BUFFER); for (size_t i = 0; i < idx.size(); i += 3) for (int k = 0; k < 3; k++) { int va = m.F[i / 3][k], vb = m.F[i / 3][(k + 1) % 3]; if (va < vb) { e.push_back(idx[i + k]); e.push_back(idx[i + (k + 1) % 3]); } } } }
      glGenBuffers(1, &g.lb); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.lb); glBufferData(GL_ELEMENT_ARRAY_BUFFER, e.size() * 4, e.data(), GL_STATIC_DRAW); g.lines = (GLsizei)e.size();
      glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.ib);
    }
    if (g.lb) {
      Vec3f lc(0.05f, 0.08f, 0.11f); glUniform1i(pMesh_["uMode"], 0); glUniform3fv(pMesh_["uBase"], 1, lc.data()); glUniform1f(pMesh_["uAlpha"], 0.55f);
      glVertexAttribI4ui(3, 0, 0, 0, 0); if (g.va) glDisableVertexAttribArray(3);
      glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.lb); glDrawElements(GL_LINES, g.lines, GL_UNSIGNED_INT, nullptr); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.ib);
      if (g.va) glEnableVertexAttribArray(3);
    }
  }
  glBindVertexArray(0);
}

void Viewer::drawLive(const Mat4& V, const Mat4& P, int h, bool color) {
  const LiveMesh& lm = scan_->liveMesh();
  if (lm.epoch() != liveEpoch_) { for (auto& c : chunks_) { glDeleteBuffers(1, &c.second.vb); glDeleteVertexArrays(1, &c.second.vao); } chunks_.clear(); liveEpoch_ = lm.epoch(); liveVer_ = 0; }
  liveVer_ = lm.forChanged(liveVer_, [&](uint64_t k, const LiveChunk& c) {
    GpuChunk& g = chunks_[k];
    if (!g.vao) {
      glGenVertexArrays(1, &g.vao); glGenBuffers(1, &g.vb); glBindVertexArray(g.vao); glBindBuffer(GL_ARRAY_BUFFER, g.vb);
      glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LiveVertex), (void*)0);
      glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_BYTE, GL_TRUE, sizeof(LiveVertex), (void*)offsetof(LiveVertex, n));
      glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(LiveVertex), (void*)offsetof(LiveVertex, c));
    }
    glBindBuffer(GL_ARRAY_BUFFER, g.vb); glBufferData(GL_ARRAY_BUFFER, c.v.size() * sizeof(LiveVertex), c.v.data(), GL_DYNAMIC_DRAW);
    g.n = (GLsizei)c.v.size(); g.lo = c.lo; g.hi = c.hi;
  });
  glUseProgram(pMesh_.id);
  Mat4 M = Mat4::Identity(); Vec3f base(0.62f, 0.68f, 0.74f);
  glUniformMatrix4fv(pMesh_["uM"], 1, GL_FALSE, M.data()); glUniformMatrix4fv(pMesh_["uV"], 1, GL_FALSE, V.data()); glUniformMatrix4fv(pMesh_["uPr"], 1, GL_FALSE, P.data());
  glUniform1i(pMesh_["uMode"], color ? 1 : 0); glUniform3fv(pMesh_["uBase"], 1, base.data()); glUniform1f(pMesh_["uAlpha"], 1); glUniform1i(pMesh_["uTex"], 0); glUniform1i(pMesh_["uHasC"], 1); glUniform1i(pMesh_["uOrtho"], 0); glUniform1i(pMesh_["uClip"], 0);
  glUniform1i(pMesh_["uT"], 0); glUniform1i(pMesh_["uFeat"], 1); glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, featTex_); glActiveTexture(GL_TEXTURE0);
  glVertexAttribI4ui(3, 0, 0, 0, 0);
  for (auto& c : chunks_) if (c.second.n) { glBindVertexArray(c.second.vao); glDrawArrays(GL_TRIANGLES, 0, c.second.n); }
  // aktuelles Bild des Scanners
  if (lv_.no != frNo_) { glBindBuffer(GL_ARRAY_BUFFER, frVb_); glBufferData(GL_ARRAY_BUFFER, lv_.frame.size() * sizeof(LiveVertex), lv_.frame.data(), GL_DYNAMIC_DRAW); frN_ = (GLsizei)lv_.frame.size(); frNo_ = lv_.no; }
  if (frN_ && lv_.active) {
    glUseProgram(pPoint_.id);
    glUniformMatrix4fv(pPoint_["uM"], 1, GL_FALSE, M.data()); glUniformMatrix4fv(pPoint_["uV"], 1, GL_FALSE, V.data()); glUniformMatrix4fv(pPoint_["uPr"], 1, GL_FALSE, P.data());
    glUniform1f(pPoint_["uSize"], std::max(1.5f, h / 900.f)); glUniform1f(pPoint_["uWorld"], lv_.scanning ? 0.55f : 1.1f); glUniform1f(pPoint_["uH"], (float)h);
    glUniform1i(pPoint_["uMode"], 5); glUniform1i(pPoint_["uClip"], 0); glUniform1f(pPoint_["uAlpha"], lv_.scanning ? 0.75f : 1.f);
    glVertexAttrib3f(1, 0, 0, 0); glVertexAttribI4ui(3, 0, 0, 0, 0);
    glBindVertexArray(frVao_); glDrawArrays(GL_POINTS, 0, frN_);
  }
  glBindVertexArray(0);
}

void Viewer::drawSegs(const std::vector<Seg>& S, const std::vector<Dot>& D, const Mat4& VP, int w, int h, float alpha, bool depth) {
  if (depth) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  if (!S.empty()) {
    struct LV { float a[3], b[3]; uint8_t c[4]; float k[3]; };
    std::vector<LV> v; v.reserve(S.size() * 6);
    for (auto& s : S) { LV q; memcpy(q.a, s.a.data(), 12); memcpy(q.b, s.b.data(), 12); memcpy(q.c, s.c.data(), 4); q.k[2] = s.w; const float K[6][2] = {{0, -1}, {1, -1}, {1, 1}, {0, -1}, {1, 1}, {0, 1}}; for (auto& k : K) { q.k[0] = k[0]; q.k[1] = k[1]; v.push_back(q); } }
    glUseProgram(pLine_.id); glUniformMatrix4fv(pLine_["uVP"], 1, GL_FALSE, VP.data()); glUniform2f(pLine_["uS"], w * 0.5f, h * 0.5f); glUniform1f(pLine_["uAlpha"], alpha);
    glBindVertexArray(lineVao_); glBindBuffer(GL_ARRAY_BUFFER, lineVb_); glBufferData(GL_ARRAY_BUFFER, v.size() * sizeof(LV), v.data(), GL_STREAM_DRAW);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LV), (void*)offsetof(LV, a)); glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(LV), (void*)offsetof(LV, b));
    glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(LV), (void*)offsetof(LV, c)); glEnableVertexAttribArray(3); glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, sizeof(LV), (void*)offsetof(LV, k));
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)v.size());
  }
  if (!D.empty()) {
    struct DV { float p[3]; uint8_t c[4]; float s; };
    std::vector<DV> v; for (auto& d : D) { DV q; memcpy(q.p, d.p.data(), 12); memcpy(q.c, d.c.data(), 4); q.s = d.s; v.push_back(q); }
    glUseProgram(pDot_.id); glUniformMatrix4fv(pDot_["uVP"], 1, GL_FALSE, VP.data()); glUniform1f(pDot_["uAlpha"], alpha);
    glBindVertexArray(dotVao_); glBindBuffer(GL_ARRAY_BUFFER, dotVb_); glBufferData(GL_ARRAY_BUFFER, v.size() * sizeof(DV), v.data(), GL_STREAM_DRAW);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DV), (void*)0); glEnableVertexAttribArray(1); glVertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(DV), (void*)12); glEnableVertexAttribArray(2); glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(DV), (void*)16);
    glDrawArrays(GL_POINTS, 0, (GLsizei)v.size());
  }
  glBindVertexArray(0); glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST);
}
void Viewer::grid(std::vector<Seg>& out, char up, float fl, const Vec3f& c, float r) {
  float step = 1; while (r / step > 14) step *= step == 1 || step == 10 || step == 100 ? 5 : 2;
  int n = std::min(24, (int)std::ceil(r * 1.6f / step) + 2);
  int a = 0, b = up == 'z' ? 1 : 2, u = up == 'z' ? 2 : 1;
  float ca = std::round(c[a] / step) * step, cb = std::round(c[b] / step) * step;
  for (int i = -n; i <= n; i++) for (int k = 0; k < 2; k++) {
    float v = (k ? cb : ca) + i * step; bool major = std::lround(v / step) % 5 == 0, axis = std::fabs(v) < step * 0.01f;
    const int P = 6;       // stückweise, damit das Raster nach aussen ausblendet
    for (int p = -P; p < P; p++) {
      float t0 = (float)p / P * n * step, t1 = (float)(p + 1) / P * n * step, m = std::hypot(i * step, (t0 + t1) / 2) / (n * step), al = std::clamp(1 - m * m, 0.f, 1.f) * (axis ? 0.75f : major ? 0.42f : 0.2f);
      if (al < 0.02f) continue;
      Seg s; s.a[u] = s.b[u] = fl; s.a[k ? b : a] = s.b[k ? b : a] = v; s.a[k ? a : b] = (k ? ca : cb) + t0; s.b[k ? a : b] = (k ? ca : cb) + t1;
      Rgba col = axis ? (k ? Rgba{214, 92, 92, 255} : Rgba{92, 140, 224, 255}) : Rgba{120, 140, 165, 255}; col[3] = (uint8_t)(255 * al);
      s.c = col; s.w = 1.1f; out.push_back(s);
    }
  }
}

void Viewer::render(int w, int h, bool shot) {      // mu_ gehalten
  glViewport(0, 0, w, h);
  glClearColor(st_.bg.x(), st_.bg.y(), st_.bg.z(), 1); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA); glDisable(GL_CULL_FACE); glDepthFunc(GL_LEQUAL);
  glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE); glUseProgram(pBg_.id); glUniform3fv(pBg_["uBg"], 1, st_.bg.data()); glBindVertexArray(bgVao_); glDrawArrays(GL_TRIANGLES, 0, 3); glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST);
  BBox bb = bounds();
  Camera c = cam_;
  if (shot && bb.valid()) {
    c.target = bb.center(); c.dist = std::max(5.f, bb.diag() * 0.5f) / std::sin(kFov / 2) * 1.02f;
  }
  const float R = bb.valid() ? std::max(5.f, bb.diag() / 2) : 150, r = R + (bb.valid() ? (bb.center() - c.target).norm() : 0) + (scan_ ? 500 : 0);
  V_ = viewM(c); P_ = projM(c, (float)w / h, r * 1.6f);
  const Mat4 VP = P_ * V_;
  const char up = upAxis();
  const float px = std::max(1.f, std::min(w, h) / 420.f);
  std::vector<Seg> gs;
  if (st_.grid && !shot) { float fl = !bb.valid() ? 0 : up == 'z' ? bb.lo.z() : bb.lo.y(); if (up == 'z' && std::fabs(fl) < R * 0.02f) fl = 0; grid(gs, up, fl - R * 0.001f, bb.valid() ? bb.center() : Vec3f(Vec3f::Zero()), R); for (auto& s : gs) s.w *= px * 0.8f; }
  if (scan_) drawLive(V_, P_, h, st_.mode == "color");
  std::vector<std::pair<const ViewItem*, DocState>> late;
  for (auto& it : items_) {
    if (!it.visible || !it.doc) continue;
    DocState s = it.doc->state();
    bool asPoints = s.cloud && !s.cloud->empty() && (st_.points || !s.mesh || s.mesh->empty());
    Vec3f base(0.70f, 0.755f, 0.81f);
    if (it.color) base = Vec3f(it.color >> 16 & 255, it.color >> 8 & 255, it.color & 255) / 255.f;
    if (asPoints) {
      GpuCloud& g = gpuCloud(s);
      glUseProgram(pPoint_.id); Mat4 M = it.pose.matrix();
      glUniformMatrix4fv(pPoint_["uM"], 1, GL_FALSE, M.data()); glUniformMatrix4fv(pPoint_["uV"], 1, GL_FALSE, V_.data()); glUniformMatrix4fv(pPoint_["uPr"], 1, GL_FALSE, P_.data());
      glUniform1f(pPoint_["uSize"], st_.pointSize * std::max(0.5f, px * 0.45f)); glUniform1f(pPoint_["uWorld"], 0); glUniform1f(pPoint_["uH"], (float)h);
      glUniform1i(pPoint_["uMode"], st_.mode == "color" ? 1 : 0); glUniform1i(pPoint_["uHasC"], g.hasColor); glUniform3fv(pPoint_["uBase"], 1, base.data()); glUniform1f(pPoint_["uAlpha"], 1);
      glUniform1i(pPoint_["uClip"], clip_); glUniform4f(pPoint_["uPlane"], clipN_.x(), clipN_.y(), clipN_.z(), clipD_);
      glBindVertexArray(g.vao); if (!g.va) glVertexAttribI4ui(3, 0, 0, 0, 0);
      glDrawArrays(GL_POINTS, 0, g.n); glBindVertexArray(0);
      continue;
    }
    if (!s.mesh || s.mesh->empty()) continue;
    const bool org = it.active && s.original && !s.original->empty() && s.original != s.mesh && !shot;
    const int om = org ? st_.original : 0;
    const Vec3f orgC(0.93f, 0.66f, 0.38f);
    std::string mode = shot && st_.mode == "xray" ? "shaded" : st_.mode;
    if (shot && s.mesh->texture) mode = "color";
    if (om == 2) {
      int sx = std::clamp((int)(st_.split * w), 0, w);
      glEnable(GL_SCISSOR_TEST);
      glScissor(0, 0, sx, h); drawMesh(gpu(s, s.original, false), it.pose, st_, mode == "color" ? "color" : "shaded", orgC, 1, nullptr);
      glScissor(sx, 0, w - sx, h); drawMesh(gpu(s, s.mesh, true), it.pose, st_, mode, base, 1, s.part);
      glDisable(GL_SCISSOR_TEST);
    } else {
      if (mode == "xray") late.push_back({&it, s}); else drawMesh(gpu(s, s.mesh, true), it.pose, st_, mode, base, 1, s.part);
      if (om == 1) late.push_back({&it, s});
    }
  }
  if (!gs.empty()) drawSegs(gs, {}, VP, w, h, 1, true);
  for (auto& q : late) {
    if (st_.mode == "xray") drawMesh(gpu(q.second, q.second.mesh, true), q.first->pose, st_, "xray", Vec3f(0.6f, 0.8f, 1), 1, q.second.part);
    if (st_.original == 1 && q.first->active && q.second.original && q.second.original != q.second.mesh) {
      // leicht nach hinten versetzt: sichtbar nur, wo das Original wirklich vorsteht
      glDepthMask(GL_FALSE); glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(2, 8);
      drawMesh(gpu(q.second, q.second.original, false), q.first->pose, st_, "shaded", Vec3f(0.98f, 0.62f, 0.25f), 0.5f, nullptr);
      glDisable(GL_POLYGON_OFFSET_FILL); glDepthMask(GL_TRUE);
    }
  }
  if (shot) return;
  std::vector<Seg> S = segs_; std::vector<Dot> D = dots_;
  for (auto& s : S) s.w *= px; for (auto& d : D) d.s *= px;
  if (st_.axes) { float L = R * 0.35f; Vec3f o = Vec3f::Zero(); S.push_back({o, Vec3f(L, 0, 0), {235, 87, 87, 255}, 2 * px}); S.push_back({o, Vec3f(0, L, 0), {111, 207, 151, 255}, 2 * px}); S.push_back({o, Vec3f(0, 0, L), {86, 145, 240, 255}, 2 * px}); }
  if (scan_ && lv_.active) {
    // Scanner als Sichtpyramide mit optimalem Bereich
    const RigModel& m = lv_.cam;
    if (m.w > 0) {
      Rgba col = !lv_.scanning ? Rgba{120, 190, 255, 255} : lv_.tracked ? Rgba{70, 220, 130, 255} : Rgba{240, 80, 70, 255};
      Rgba dim = col; dim[3] = 90;
      Vec3f o = lv_.pose.translation(), q[4], f[4];
      for (int k = 0; k < 4; k++) { float u = k == 0 || k == 3 ? 0 : m.w - 1, v = k < 2 ? 0 : m.h - 1; q[k] = lv_.pose * m.backproject(u, v, 22); f[k] = lv_.pose * m.backproject(u, v, lv_.zMin); }
      if (!follow_) for (int k = 0; k < 4; k++) { S.push_back({o, q[k], col, 2 * px}); S.push_back({q[k], q[(k + 1) % 4], col, 2 * px}); S.push_back({q[k], f[k], dim, 1.2f * px}); S.push_back({f[k], f[(k + 1) % 4], dim, 1.2f * px}); }
      for (auto& p : lv_.markers) D.push_back({p, {255, 214, 64, 255}, 9 * px});
    }
  }
  if (!S.empty() || !D.empty()) { drawSegs(S, D, VP, w, h, 0.28f, false); drawSegs(S, D, VP, w, h, 1, true); }
}

bool Viewer::draw() {
  std::lock_guard<std::mutex> l(mu_);
  if (!ready_) return false;
  bool more = false;
  double t = now();
  for (auto& m : meshes_) m.second.used = false;
  for (auto& c : clouds_) c.second.used = false;
  if (scan_) scan_->liveView(lv_, lv_.no);      // neu gezeichnet wird im Takt der App (30-mal je Sekunde), nicht mit jedem Bild des Displays
  if (autoFit_ && !scan_) { BBox b = bounds(); if (b.valid()) { cam_.target = b.center(); cam_.dist = fitDist(b); if (cam_.q.isApprox(Eigen::Quaternionf::Identity())) { Json a = Json::object(); (void)a; cam_.q = Eigen::Quaternionf(Eigen::AngleAxisf(0.42f, Vec3f::UnitX()) * Eigen::AngleAxisf(-0.6f, Vec3f::UnitY())); if (upAxis() == 'z') cam_.q = cam_.q * Eigen::Quaternionf(Eigen::AngleAxisf(-(float)M_PI / 2, Vec3f::UnitX())); } autoFit_ = false; fitted_ = true; } }
  if (animDur_ > 0) {
    float k = (float)std::clamp((t - animT0_) / animDur_, 0., 1.), e = k * k * (3 - 2 * k);
    cam_.q = from_.q.slerp(e, to_.q); cam_.target = from_.target + (to_.target - from_.target) * e; cam_.dist = from_.dist * std::pow(to_.dist / from_.dist, e);
    if (k >= 1) { cam_ = to_; animDur_ = 0; } else more = true;
  }
  if (follow_ && scan_ && lv_.active) {
    // hinter dem Scanner: gleiche Blickrichtung, etwas zurückgesetzt; ruhig nachgeführt
    Camera g; Mat3f flip = Vec3f(1, -1, -1).asDiagonal();
    float z = std::max(120.f, (lv_.zMin + lv_.zMax) / 2);
    g.q = Eigen::Quaternionf(Mat3f(flip * lv_.pose.linear().transpose())); g.target = lv_.pose * Vec3f(0, 0, z); g.dist = z * 1.45f;
    if (!liveInit_) { cam_ = g; liveInit_ = true; }
    float a = 0.14f; cam_.q = cam_.q.slerp(a, g.q); cam_.target += (g.target - cam_.target) * a; cam_.dist += (g.dist - cam_.dist) * a;
  }
  GLint fb = 0; glGetIntegerv(GL_FRAMEBUFFER_BINDING, &fb);
  render(w_, h_, false);
  if (!shots_.empty()) takeShot();
  glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)fb);
  for (auto it = meshes_.begin(); it != meshes_.end();) { if (!it->second.used) { freeMesh(it->second); it = meshes_.erase(it); } else ++it; }
  for (auto it = clouds_.begin(); it != clouds_.end();) { if (!it->second.used) { glDeleteVertexArrays(1, &it->second.vao); GLuint b[] = {it->second.vb, it->second.va}; glDeleteBuffers(2, b); it = clouds_.erase(it); } else ++it; }
  if (!scan_ && !chunks_.empty()) { for (auto& c : chunks_) { glDeleteBuffers(1, &c.second.vb); glDeleteVertexArrays(1, &c.second.vao); } chunks_.clear(); liveVer_ = 0; liveEpoch_ = 0; }
  if (GLenum e = glGetError()) { static int n = 0; if (n++ < 10) LOGW("gl", "GL-Fehler 0x%x", e); }
  return more;
}
void Viewer::takeShot() {
  for (auto& s : shots_) {
    int w = std::clamp(s.w, 16, 4096), h = std::clamp(s.h, 16, 4096);
    GLuint fb[2], rb[3]; glGenFramebuffers(2, fb); glGenRenderbuffers(3, rb);
    glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[0]); glRenderbufferStorageMultisample(GL_RENDERBUFFER, 4, GL_RGBA8, w, h); glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[0]);
    glBindRenderbuffer(GL_RENDERBUFFER, rb[1]); glRenderbufferStorageMultisample(GL_RENDERBUFFER, 4, GL_DEPTH_COMPONENT24, w, h); glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rb[1]);
    bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    if (ok) {
      shot_ = true; render(w, h, true); shot_ = false;
      glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb[1]); glBindRenderbuffer(GL_RENDERBUFFER, rb[2]); glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, w, h); glFramebufferRenderbuffer(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb[2]);
      glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_NEAREST);
      glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
      std::vector<uint8_t> px((size_t)w * h * 4); glPixelStorei(GL_PACK_ALIGNMENT, 4); glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
      ok = writePng(s.path, px.data(), w, h);
    }
    if (!ok) LOGW("gl", "Vorschaubild konnte nicht erstellt werden");
    glDeleteFramebuffers(2, fb); glDeleteRenderbuffers(3, rb);
  }
  shots_.clear();
}

// ---- Befehle ----------------------------------------------------------------------------------------
void Viewer::scene(std::vector<ViewItem> items) { std::lock_guard<std::mutex> l(mu_); bool was = !items_.empty(); items_ = std::move(items); if (!was && !items_.empty()) autoFit_ = true; }
void Viewer::scanner(std::shared_ptr<ScannerSession> s) {
  std::lock_guard<std::mutex> l(mu_);
  if (s != scan_) { lv_ = LiveView(); liveInit_ = false; liveEpoch_ = 0; }
  scan_ = std::move(s);
}

Json Viewer::command(const std::string& cmd, const Json& a) {
  Json r = Json::object();
  if (cmd == "pick" || cmd == "pickOriginal") return pick(a["x"].f(), a["y"].f(), cmd == "pickOriginal");
  if (cmd == "select") return select(a);
  std::lock_guard<std::mutex> l(mu_);
  if (cmd == "style") {
    if (a.has("mode")) st_.mode = a["mode"].s(); if (a.has("wire")) st_.wire = a["wire"].b(); if (a.has("points")) st_.points = a["points"].b(); if (a.has("pointSize")) st_.pointSize = std::clamp(a["pointSize"].f(), 0.5f, 30.f);
    if (a.has("grid")) st_.grid = a["grid"].b(); if (a.has("axes")) st_.axes = a["axes"].b(); if (a.has("heatRange")) st_.heat = a["heatRange"].f(1); if (a.has("ortho")) st_.ortho = a["ortho"].b();
    if (a.has("original")) st_.original = a["original"].i(); if (a.has("split")) st_.split = a["split"].f(0.5f); if (a["background"].size() == 3) st_.bg = v3(a["background"]);
  } else if (cmd == "view") {
    std::string d = a["dir"].s("fit");
    Camera c = animDur_ > 0 ? to_ : cam_; BBox b = bounds();
    if (b.valid()) { c.target = b.center(); c.dist = fitDist(b); }
    float ax = 0, ay = 0; bool set = d != "fit"; const float h = (float)M_PI / 2;
    if (d == "back") ay = 2 * h; else if (d == "left") ay = h; else if (d == "right") ay = -h; else if (d == "top") ax = h; else if (d == "bottom") ax = -h; else if (d == "iso") { ax = 0.55f; ay = -0.7f; }
    if (set) { c.q = Eigen::Quaternionf(Eigen::AngleAxisf(ax, Vec3f::UnitX()) * Eigen::AngleAxisf(ay, Vec3f::UnitY())); if (upAxis() == 'z') c.q = c.q * Eigen::Quaternionf(Eigen::AngleAxisf(-h, Vec3f::UnitX())); }
    follow_ = false; autoFit_ = false; fitted_ = true;
    animateTo(c, 0.3f);
  } else if (cmd == "inset") { insTop_ = std::max(0.f, a["top"].f()); insBottom_ = std::max(0.f, a["bottom"].f()); refit(); }
  else if (cmd == "follow") { follow_ = a["mode"].s() == "scanner"; if (follow_) { animDur_ = 0; autoFit_ = false; } }
  else if (cmd == "highlight") { highlight_.clear(); for (auto& i : a["ids"].items()) highlight_.push_back(i.i()); hlVersion_++; }
  else if (cmd == "clip") { clip_ = a["enabled"].b(); if (a["n"].size() == 3) { clipN_ = v3(a["n"]); clipD_ = a["d"].f(); } }
  else if (cmd == "screenshot") { shots_.push_back({a["path"].s(), a["w"].i(512), a["h"].i(512)}); r["ok"] = true; }
  else if (cmd == "project") {
    BBox b = bounds(); float R = (b.valid() ? std::max(5.f, b.diag() / 2) + (b.center() - cam_.target).norm() : 150) + (scan_ ? 500 : 0);
    Mat4 VP = projM(cam_, (float)w_ / h_, R * 1.6f) * viewM(cam_);
    Json p = Json::array();
    for (auto& q : a["points"].items()) { Vec3f v = v3(q); Eigen::Vector4f c = VP * Eigen::Vector4f(v.x(), v.y(), v.z(), 1); bool vis = c.w() > 1e-4f; float x = vis ? (c.x() / c.w() * .5f + .5f) * w_ : 0, y = vis ? (.5f - c.y() / c.w() * .5f) * h_ : 0; vis = vis && x > -50 && y > -50 && x < w_ + 50 && y < h_ + 50; Json e = Json::array(); e.push(x); e.push(y); e.push(vis ? 1 : 0); p.push(e); }
    r["points"] = p;
  } else if (cmd == "overlay") {
    segs_.clear(); dots_.clear();
    for (auto& q : a["items"].items()) {
      std::string t = q["t"].s(); Rgba c = colorOf(q["color"].s(), {90, 200, 255, 255}); float w = q["width"].f(2.2f);
      if (t == "line") segs_.push_back({v3(q["a"]), v3(q["b"]), c, w});
      else if (t == "point") dots_.push_back({v3(q["p"]), c, q["size"].f(9)});
      else if (t == "polyline") { const Json& p = q["points"]; int n = (int)p.size(); for (int i = 0; i + 1 < n; i++) segs_.push_back({v3(p[i]), v3(p[i + 1]), c, w}); if (q["closed"].b() && n > 2) segs_.push_back({v3(p[n - 1]), v3(p[0]), c, w}); }
      else if (t == "circle") { Vec3f o = v3(q["c"]), n = v3(q["n"]); float R = q["r"].f(); if (n.norm() < 1e-6f) continue; n.normalize(); Vec3f u = n.unitOrthogonal(), v = n.cross(u); const int K = 72; for (int i = 0; i < K; i++) { float s = i * 2 * (float)M_PI / K, e = (i + 1) * 2 * (float)M_PI / K; segs_.push_back({o + R * (u * std::cos(s) + v * std::sin(s)), o + R * (u * std::cos(e) + v * std::sin(e)), c, w}); } }
      else if (t == "plane") {
        Vec3f o = v3(q["p"]), n = v3(q["n"]); float z = q["size"].f(20) / 2; if (n.norm() < 1e-6f) continue; n.normalize(); Vec3f ref = std::fabs(n.y()) < 0.9f ? Vec3f(0, 1, 0) : Vec3f(1, 0, 0), u = ref.cross(n).normalized(), v = n.cross(u);
        Rgba d = c; d[3] = (uint8_t)(c[3] * 0.35f);
        Vec3f k[4] = {o - u * z - v * z, o + u * z - v * z, o + u * z + v * z, o - u * z + v * z};
        for (int i = 0; i < 4; i++) segs_.push_back({k[i], k[(i + 1) % 4], c, w});
        for (int i = 1; i < 8; i++) { float s = -z + 2 * z * i / 8; segs_.push_back({o + u * s - v * z, o + u * s + v * z, d, 1}); segs_.push_back({o + v * s - u * z, o + v * s + u * z, d, 1}); }
      } else if (t == "axis") {
        Vec3f o = v3(q["p"]), d = v3(q["d"]); float L = q["len"].f(20); if (d.norm() < 1e-6f) continue; d.normalize();
        // Strichpunktlinie wie in technischen Zeichnungen
        float s = 0, dash = L / 14; int k = 0; while (s < L) { float e = std::min(L, s + (k % 2 ? dash * 0.25f : dash)); segs_.push_back({o + d * s, o + d * e, c, w}); s = e + dash * 0.35f; k++; }
      }
    }
  } else throw Error("Unbekannter Befehl: " + cmd);
  return r;
}

Json Viewer::pick(float x, float y, bool original) {
  std::vector<ViewItem> items; Vec3f o, d; bool pts, clip; Vec3f cn; float cd, px;
  { std::lock_guard<std::mutex> l(mu_); items = items_; ray(x, y, o, d); pts = st_.points; clip = clip_; cn = clipN_; cd = clipD_; px = 2 * std::tan(kFov / 2) / h_ * std::max(1.f, std::min(w_, h_) / 420.f); }
  Json r = Json::object(); r["hit"] = false;
  float best = 1e30f;
  for (size_t i = 0; i < items.size(); i++) {
    auto& it = items[i];
    if (!it.visible || !it.doc) continue;
    DocState s = it.doc->state();
    Eigen::Affine3f I = it.pose.inverse();
    Vec3f lo = I * o, ld = I.linear() * d; float len = ld.norm(); ld /= len;
    MeshPtr m = original ? s.original : s.mesh;
    if (m && !m->empty() && !(pts && !original && s.cloud)) {
      auto idx = it.doc->index(m);
      float off = 0;
      for (int g = 0; g < 64; g++) {
        RayHit h = idx->raycast(lo + ld * off, ld);
        if (h.face < 0) break;
        Vec3f p = it.pose * h.p; float t = (p - o).norm();
        if (clip && cn.dot(p) + cd < 0) { off += h.t + 1e-3f * std::max(1.f, h.t * 0.01f); continue; }
        if (t < best) {
          best = t; r["hit"] = true; r["doc"] = i; r["face"] = h.face; r["p"] = Json::vec(p, 3);
          Vec3f n = faceNormal(*m, h.face);
          if (m->N.size() == m->V.size()) { Vec3f q = Vec3f::Zero(); for (int k = 0; k < 3; k++) q += h.bary[k] * m->N[m->F[h.face][k]]; if (q.norm() > 0.1f && q.normalized().dot(n) > 0.9f) n = q.normalized(); }
          r["n"] = Json::vec((I.linear().transpose() * n).normalized(), 3);
          r["feature"] = !original && s.part && h.face < (int)m->tag.size() ? m->tag[h.face] : -1;
          // Fangpunkt: Ecke des Dreiecks oder Merkmalsgrenze in Fingernähe, sonst der Punkt selbst
          Vec3f sp = p; float bd = t * px * 14;
          for (int k = 0; k < 3; k++) { Vec3f v = it.pose * m->V[m->F[h.face][k]]; float q = (v - p).norm(); if (q < bd) { bd = q; sp = v; } }
          r["snap"] = Json::vec(sp, 3);
        }
        break;
      }
    } else if (!original && s.cloud && !s.cloud->empty()) {
      const auto& P = s.cloud->P; const size_t B = 64; std::vector<std::pair<float, int>> b(B, {1e30f, -1});
      parallelFor(B, 1, [&](size_t k) { for (size_t j = P.size() * k / B; j < P.size() * (k + 1) / B; j++) { Vec3f q = P[j] - lo; float t = q.dot(ld); if (t <= 0) continue; float e = (q - ld * t).norm(); if (e < t * px * 7 && t < b[k].first) b[k] = {t, (int)j}; } });
      auto m2 = *std::min_element(b.begin(), b.end());
      if (m2.second >= 0) { Vec3f p = it.pose * P[m2.second]; float t = (p - o).norm(); if (t < best && !(clip && cn.dot(p) + cd < 0)) { best = t; r["hit"] = true; r["doc"] = i; r["face"] = -1; r["p"] = Json::vec(p, 3); r["n"] = Json::vec(s.cloud->N.size() == P.size() ? Vec3f((I.linear().transpose() * s.cloud->N[m2.second]).normalized()) : Vec3f(-d), 3); r["feature"] = -1; r["snap"] = Json::vec(p, 3); } }
    }
  }
  return r;
}

Json Viewer::select(const Json& a) {
  ViewItem it; Mat4 MVP; int w, h; bool found = false, clip; Vec3f eye, cn; float cd; bool ortho, showPts; Vec3f fwd;
  {
    std::lock_guard<std::mutex> l(mu_);
    for (auto& i : items_) if (i.active && i.doc) { it = i; found = true; }
    if (!found) throw Error("Kein aktives Objekt");
    BBox b = bounds(); float R = b.valid() ? std::max(5.f, b.diag() / 2) + (b.center() - cam_.target).norm() : 150;
    MVP = projM(cam_, (float)w_ / h_, R * 1.6f) * viewM(cam_) * it.pose.matrix(); w = w_; h = h_; ortho = st_.ortho; showPts = st_.points; clip = clip_; cn = clipN_; cd = clipD_;
    eye = cam_.target + cam_.q.conjugate() * Vec3f(0, 0, cam_.dist); fwd = cam_.q.conjugate() * Vec3f(0, 0, -1);
  }
  DocState s = it.doc->state();
  const bool onMesh = s.mesh && !s.mesh->empty();
  if (!onMesh && (!s.cloud || s.cloud->empty())) throw Error("Nichts geladen");
  const size_t cnt = onMesh ? s.mesh->F.size() : s.cloud->size();
  std::string kind = a["kind"].s("lasso"), op = a["op"].s("add");
  bool through = a["through"].b() || !onMesh || (showPts && s.cloud);
  std::vector<Vec2f> poly; const Json& pj = a["points"]; for (int i = 0; i + 1 < (int)pj.size(); i += 2) poly.push_back({pj[i].f(), pj[i + 1].f()});
  float rad = a["radius"].f(30);
  if (poly.empty() || (kind == "lasso" && poly.size() < 3) || (kind == "rect" && poly.size() < 2)) { Json r = Json::object(); size_t n = 0; if (s.sel) for (auto v : *s.sel) n += v; r["selected"] = n; return r; }
  if (kind == "rect") { Vec2f p = poly.front(), q = poly.back(); poly = {p, {q.x(), p.y()}, q, {p.x(), q.y()}}; }
  // Maske in halber Auflösung statt Punkt-in-Polygon je Dreieck
  const int mw = w / 2 + 1, mh = h / 2 + 1; std::vector<uint8_t> mask((size_t)mw * mh, 0);
  if (kind == "brush") {
    float R = rad / 2; auto disc = [&](Vec2f c) { for (int y = std::max(0, (int)(c.y() - R)); y <= std::min(mh - 1, (int)(c.y() + R)); y++) for (int x = std::max(0, (int)(c.x() - R)); x <= std::min(mw - 1, (int)(c.x() + R)); x++) if ((x - c.x()) * (x - c.x()) + (y - c.y()) * (y - c.y()) <= R * R) mask[(size_t)y * mw + x] = 1; };
    for (size_t i = 0; i < poly.size(); i++) { Vec2f p = poly[i] / 2, q = poly[i ? i - 1 : 0] / 2; int n = 1 + (int)((p - q).norm() / std::max(1.f, R / 2)); for (int k = 0; k <= n; k++) disc(q + (p - q) * (float)k / n); }
  } else for (int y = 0; y < mh; y++) {
    float py = y * 2 + 1.f; std::vector<float> xs;
    for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) if ((poly[i].y() > py) != (poly[j].y() > py)) xs.push_back((poly[j].x() - poly[i].x()) * (py - poly[i].y()) / (poly[j].y() - poly[i].y()) + poly[i].x());
    std::sort(xs.begin(), xs.end());
    for (size_t i = 0; i + 1 < xs.size(); i += 2) for (int x = std::max(0, (int)std::ceil(xs[i] / 2)); x <= std::min(mw - 1, (int)std::floor(xs[i + 1] / 2)); x++) mask[(size_t)y * mw + x] = 1;
  }
  std::vector<uint8_t> sel(cnt, 0);
  if (op != "set" && s.sel && s.sel->size() == cnt) sel = *s.sel;
  auto idx = through ? nullptr : it.doc->index(s.mesh);
  Eigen::Affine3f I = it.pose.inverse(); Vec3f le = I * eye, lf = (I.linear() * fwd).normalized();
  const uint8_t val = op != "sub"; std::atomic<size_t> total{0};
  parallelFor(cnt, 2048, [&](size_t i) {
    Vec3f c, n = Vec3f::Zero();
    if (onMesh) { const Mesh& m = *s.mesh; const Vec3i& f = m.F[i]; c = (m.V[f[0]] + m.V[f[1]] + m.V[f[2]]) / 3; n = (m.V[f[1]] - m.V[f[0]]).cross(m.V[f[2]] - m.V[f[0]]); } else c = s.cloud->P[i];
    if (sel[i] != val) {
      Eigen::Vector4f q = MVP * Eigen::Vector4f(c.x(), c.y(), c.z(), 1);
      if (q.w() > 1e-4f) {
        int x = (int)((q.x() / q.w() * .5f + .5f) * w / 2), y = (int)((.5f - q.y() / q.w() * .5f) * h / 2);
        if (x >= 0 && y >= 0 && x < mw && y < mh && mask[(size_t)y * mw + x] && !(clip && cn.dot(it.pose * c) + cd < 0)) {
          bool vis = true;
          if (!through) {
            Vec3f dir = ortho ? lf : (c - le).normalized(); float dist = ortho ? 1e4f : (c - le).norm();
            vis = n.dot(dir) < 0;
            if (vis) { Vec3f o = ortho ? Vec3f(c - lf * 1e4f) : le; RayHit hit = idx->raycast(o, dir, dist * 1.01f); vis = hit.face < 0 || hit.face == (int)i || hit.t > dist * 0.998f - 0.05f; if (!vis && clip) vis = cn.dot(it.pose * hit.p) + cd < 0; }
          }
          if (vis) sel[i] = val;
        }
      }
    }
    if (sel[i]) total++;
  });
  it.doc->setSelection(std::move(sel));
  Json r = Json::object(); r["selected"] = total.load();
  return r;
}
}  // namespace scany
