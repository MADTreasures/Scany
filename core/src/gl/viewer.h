// 3D-Ansicht (OpenGL ES 3): Netze, Punktwolken, Live-Scan, Merkmalfarben, Heatmap, Hilfsgeometrie, Auswahl, Antippen.
#pragma once
#include <GLES3/gl3.h>

#include <map>
#include <memory>
#include <mutex>

#include "doc/document.h"
#include "recon/session.h"
namespace scany {

using DocPtr = std::shared_ptr<Document>;
struct ViewItem { DocPtr doc; Eigen::Affine3f pose = Eigen::Affine3f::Identity(); bool visible = true, active = false; uint32_t color = 0; };

class Viewer {
 public:
  // nur im GL-Thread
  void init();
  void resize(int w, int h);
  bool draw();
  // beliebiger Thread
  void scene(std::vector<ViewItem> items);
  void scanner(std::shared_ptr<ScannerSession> s);
  Json command(const std::string& cmd, const Json& a);
  void gesture(int type, float dx, float dy, float scale, float fx, float fy);

 private:
  struct Camera { Eigen::Quaternionf q = Eigen::Quaternionf::Identity(); Vec3f target{0, 0, 0}; float dist = 400; };   // q: Blick <- Welt
  struct Style { std::string mode = "shaded"; bool wire = false, points = false, grid = true, axes = false, ortho = false; float pointSize = 3, heat = 1, split = 0.5f; int original = 0; Vec3f bg{0.055f, 0.066f, 0.085f}; };
  struct Seg { Vec3f a, b; Rgba c; float w; };
  struct Dot { Vec3f p; Rgba c; float s; };
  struct GpuMesh { MeshPtr mesh; SelPtr sel; PartPtr part; std::shared_ptr<const std::vector<float>> dev; GLuint vao = 0, vb = 0, va = 0, vd = 0, vu = 0, ib = 0, lb = 0, tex = 0; GLsizei n = 0, lines = 0; bool used = false, hasColor = false; };
  struct GpuCloud { CloudPtr cloud; SelPtr sel; GLuint vao = 0, vb = 0, va = 0; GLsizei n = 0; bool used = false, hasColor = false; };
  struct GpuChunk { GLuint vao = 0, vb = 0; GLsizei n = 0; Vec3f lo, hi; };
  struct Prog { GLuint id = 0; std::map<std::string, GLint> u; GLint operator[](const char* n); };
  struct Shot { std::string path; int w, h; };

  static GLuint build(const char* vs, const char* fs);
  GpuMesh& gpu(const DocState& s, const MeshPtr& m, bool attrs);
  GpuCloud& gpuCloud(const DocState& s);
  void freeMesh(GpuMesh& g);
  void render(int w, int h, bool shot);
  void drawMesh(GpuMesh& g, const Eigen::Affine3f& pose, const Style& st, const std::string& mode, Vec3f base, float alpha, const PartPtr& part);
  void drawLive(const Eigen::Matrix4f& V, const Eigen::Matrix4f& P, int h, bool color);
  void drawSegs(const std::vector<Seg>& s, const std::vector<Dot>& d, const Eigen::Matrix4f& VP, int w, int h, float alpha, bool depth);
  void grid(std::vector<Seg>& out, char up, float floor, const Vec3f& c, float r);
  void takeShot();
  void updateFeatureTexture(const PartPtr& p);

  Eigen::Matrix4f viewM(const Camera& c) const;
  Eigen::Matrix4f projM(const Camera& c, float aspect, float r) const;
  void ray(float x, float y, Vec3f& o, Vec3f& d) const;
  BBox bounds() const;
  BBox boxOf(const std::shared_ptr<const void>& key, const std::vector<Vec3f>& P) const;   // zwischengespeichert
  char upAxis() const;
  void animateTo(const Camera& c, float sec);
  Json pick(float x, float y, bool original);
  Json select(const Json& a);

  mutable std::mutex mu_;
  struct BoxEntry { std::weak_ptr<const void> key; const void* p; BBox b; };
  mutable std::vector<BoxEntry> boxes_;
  int w_ = 1, h_ = 1;
  Camera cam_, from_, to_;
  double animT0_ = 0, animDur_ = 0;
  bool follow_ = false, autoFit_ = true, shot_ = false;
  bool fitted_ = false;                    // Ansicht passt noch zum Fenster: bei Grössenänderung neu einpassen, bis jemand zoomt oder schiebt
  void refit();
  float insTop_ = 0, insBottom_ = 0;     // von Bedienleisten verdeckt (px)
  float fitDist(const BBox& b) const;
  Camera live_; bool liveInit_ = false;
  Style st_;
  std::vector<ViewItem> items_;
  std::shared_ptr<ScannerSession> scan_;
  std::vector<int> highlight_;
  uint64_t hlVersion_ = 1;
  std::vector<Seg> segs_;
  std::vector<Dot> dots_;
  bool clip_ = false; Vec3f clipN_{0, 0, 1}; float clipD_ = 0;
  std::vector<Shot> shots_;
  LiveView lv_;

  // GL-Zustand
  bool ready_ = false;
  Prog pMesh_, pPoint_, pLine_, pBg_, pDot_;
  std::map<const Mesh*, GpuMesh> meshes_;
  std::map<const PointCloud*, GpuCloud> clouds_;
  std::map<uint64_t, GpuChunk> chunks_;
  uint32_t liveVer_ = 0, liveEpoch_ = 0;
  GLuint frVao_ = 0, frVb_ = 0; GLsizei frN_ = 0; uint64_t frNo_ = 0;
  GLuint lineVao_ = 0, lineVb_ = 0, dotVao_ = 0, dotVb_ = 0, bgVao_ = 0, featTex_ = 0;
  PartPtr featPart_; uint64_t featHl_ = 0;
  Eigen::Matrix4f V_, P_;
};
}  // namespace scany
