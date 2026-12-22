// Dokument: kompletter Weg vom Netz über Merkmale, Bohrungsmass, Vergleich, Druckvorbereitung bis Export und Projektdatei.
#include <sys/stat.h>

#include "check.h"
#include "doc/document.h"
#include "io/mesh_io.h"
#include "reg/marker_match.h"
using namespace scany;

// Quader 40x20x30 mit durchgehender Bohrung (Achse z), Radius r; Wandfläche leicht unrund + Rauschen
static Mesh plateWithBore(float r, float noise, float oval) {
  Mesh m;
  const int A = 96, R = 14, Z = 16;
  const float X = 20, Y = 15, H = 10;
  uint32_t seed = 7;
  auto rnd = [&] { seed = seed * 1664525u + 1013904223u; return ((seed >> 8) & 0xffff) / 65535.f - 0.5f; };
  auto ring = [&](int i, int k, float z) {       // k=0 Bohrung .. R Aussenkontur
    float a = i * 2 * (float)M_PI / A, c = std::cos(a), s = std::sin(a);
    float ro = r * (1 + oval * std::cos(2 * a));
    float t = std::min(X / std::max(1e-6f, std::fabs(c)), Y / std::max(1e-6f, std::fabs(s))), f = (float)k / R, q = ro + (t - ro) * f;
    return Vec3f(q * c, q * s, z);
  };
  auto id = [&](const Vec3f& v) { m.V.push_back(v); return (int)m.V.size() - 1; };
  auto quad = [&](int a, int b, int c, int d) { m.F.push_back({a, b, c}); m.F.push_back({a, c, d}); };
  for (int side = 0; side < 2; side++) for (int i = 0; i < A; i++) for (int k = 0; k < R; k++) {
    float z = side ? H : -H; int a = id(ring(i, k, z)), b = id(ring(i, k + 1, z)), c = id(ring(i + 1, k + 1, z)), d = id(ring(i + 1, k, z));
    if (side) quad(a, b, c, d); else quad(d, c, b, a);
  }
  for (int i = 0; i < A; i++) for (int j = 0; j < Z; j++) {
    float z0 = -H + 2 * H * j / Z, z1 = -H + 2 * H * (j + 1) / Z;
    quad(id(ring(i, R, z0)), id(ring(i + 1, R, z0)), id(ring(i + 1, R, z1)), id(ring(i, R, z1)));
    quad(id(ring(i + 1, 0, z0)), id(ring(i, 0, z0)), id(ring(i, 0, z1)), id(ring(i + 1, 0, z1)));
  }
  weldVertices(m, 1e-4f);
  for (auto& v : m.V) v += Vec3f(rnd(), rnd(), rnd()) * noise;
  computeNormals(m);
  return m;
}
static Json obj(std::initializer_list<std::pair<const char*, Json>> l) { Json j = Json::object(); for (auto& e : l) j[e.first] = e.second; return j; }

TEST(bore_to_8mm_and_back) {
  mkdir("/tmp/scany_doc", 0755);
  Mesh m = plateWithBore(3.86f, 0.06f, 0.012f);
  CHECK(meshStats(m).closed);
  ExportOptions eo; saveMesh("/tmp/scany_doc/in.ply", m, eo);
  Document d;
  Json i = d.run("import", obj({{"path", "/tmp/scany_doc/in.ply"}}));
  CHECK(i["hasMesh"].b() && i["closed"].b());
  Json f = d.run("cad.analyze", Json::object());
  int bore = -1; for (auto& e : f["features"].items()) if (e["type"].s() == "bore") bore = e["id"].i();
  printf("    %zu Formen, Bohrung %d\n", f["features"].size(), bore);
  CHECK(bore >= 0);
  Json g = d.run("cad.edit", obj({{"id", bore}, {"diameter", 8.0}}));
  double dia = 0; for (auto& e : g["features"].items()) if (e["type"].s() == "bore") dia = e["diameter"].d();
  CHECK_NEAR(dia, 8.0, 1e-9);
  // am Netz selbst nachmessen: alle Eckpunkte der Bohrungswand liegen exakt auf r = 4
  auto st = d.state(); int n = 0; float worst = 0;
  const cad::Feature* B = nullptr; for (auto& e : st.part->features) if (e.type == cad::Type::Bore) B = &e;
  CHECK(B != nullptr);
  for (size_t k = 0; k < st.mesh->F.size(); k++) if (st.mesh->tag[k] == B->id) for (int c = 0; c < 3; c++) { Vec3d v = st.mesh->V[st.mesh->F[k][c]].cast<double>() - B->p; v -= B->axis * v.dot(B->axis); worst = std::max(worst, (float)std::fabs(v.norm() - 4)); n++; }
  printf("    Bohrungswand: %d Ecken, grösste Abweichung von r=4: %.5f mm\n", n, worst);
  CHECK(n > 100); CHECK(worst < 0.002f);
  CHECK(d.info()["closed"].b());
  Json c = d.run("compare.run", obj({{"maxDist", 1.0}}));
  printf("    Vergleich: rms %.3f, max %.3f/%.3f\n", c["rms"].d(), c["maxNeg"].d(), c["maxPos"].d());
  CHECK(c["maxNeg"].d() < 0 || c["maxPos"].d() > 0);
  // Projektdatei
  d.run("save", obj({{"path", "/tmp/scany_doc/p.scany"}}));
  Document e; Json li = e.run("open", obj({{"path", "/tmp/scany_doc/p.scany"}}));
  CHECK(li["faces"].l() == d.info()["faces"].l()); CHECK(li["features"].i() == (int)st.part->features.size()); CHECK(li["hasOriginal"].b());
  // Undo
  CHECK(d.run("undo", Json::object())["canRedo"].b());
  d.run("redo", Json::object());
  // Export aller Formate
  for (const char* x : {"stl", "obj", "ply", "3mf", "step"}) { Json r = d.run("export", obj({{"path", std::string("/tmp/scany_doc/out.") + x}, {"zUp", true}, {"name", "Prüfteil"}})); printf("    %s: %lld Bytes\n", x, (long long)r["bytes"].l()); CHECK(r["bytes"].l() > 1000); }
  // Druck
  Json p = d.run("print.prepare", Json::object());
  CHECK(p["up"].s() == "z"); auto s2 = d.state(); BBox b = bboxOf(s2.mesh->V); CHECK_NEAR(b.lo.z(), 0, 1e-3); CHECK(s2.up == 'z');
  Json q = d.run("print.check", Json::object()); CHECK(q["closed"].b()); CHECK(q["volume"].d() > 1000);
}
TEST(edit_ops_and_errors) {
  Document d; bool threw = false;
  try { d.run("mesh.smooth", Json::object()); } catch (const Error& e) { threw = true; }
  CHECK(threw);
  DocState s; Mesh m = plateWithBore(5, 0.05f, 0); s.mesh = std::make_shared<const Mesh>(m); s.cloud = std::make_shared<const PointCloud>(samplePoints(m, 60000)); d.set(s);
  size_t f0 = m.F.size();
  CHECK(d.run("mesh.simplify", obj({{"percent", 50}}))["faces"].l() < (int64_t)(f0 * 0.55));
  std::vector<uint8_t> sel(d.state().mesh->F.size(), 0); sel[0] = sel[1] = 1; d.setSelection(sel);
  CHECK(d.run("select.grow", Json::object())["selected"].i() > 2);
  Json h = d.run("select.delete", Json::object()); CHECK(h["holes"].i() == 1);
  CHECK(d.run("mesh.holes", Json::object())["holes"].size() == 1);
  CHECK(d.run("mesh.fillHoles", Json::object())["closed"].b());
  CHECK(d.run("mesh.cut", obj({{"n", Json::vec(Vec3f(0, 0, 1), 3)}, {"d", 0}, {"cap", true}}))["closed"].b());
  Json p = d.run("mesh.create", obj({{"method", "poisson"}, {"depth", 7}})); CHECK(p["faces"].l() > 1000);
  int undo = 0; while (d.info()["canUndo"].b()) { d.run("undo", Json::object()); undo++; }
  CHECK(undo >= 5); CHECK(d.info()["faces"].l() == (int64_t)f0);
  // Zusammenführen: zwei Hälften, zweite verschoben
  Document a, b; DocState sa, sb; Mesh u = m, v = m; cutPlane(u, {1, 0, 0}, 6, false); cutPlane(v, {-1, 0, 0}, 6, false);
  Pose T = Pose::Identity(); T.translation() = Vec3f(1.2f, -0.8f, 0.6f); T.linear() = Eigen::AngleAxisf(0.03f, Vec3f(0.2f, 1, 0.3f).normalized()).toRotationMatrix();
  transform(v, Eigen::Affine3f(T.matrix())); computeNormals(u); computeNormals(v);
  sa.mesh = std::make_shared<const Mesh>(u); sb.mesh = std::make_shared<const Mesh>(v); a.set(sa); b.set(sb);
  Json r = docAlign(b, a, obj({{"mode", "icp"}}), {});
  Eigen::Matrix4f M; for (int k = 0; k < 16; k++) M(k / 4, k % 4) = r["matrix"][k].f();
  float err = (M * T.matrix() - Eigen::Matrix4f::Identity()).norm();
  printf("    ICP: %s, Restfehler %.4f, fitness %.2f\n", r["ok"].b() ? "ok" : "nein", err, r["fitness"].d());
  CHECK(r["ok"].b()); CHECK(err < 0.15f);
  Json ps = Json::array(); for (int k = 0; k < 16; k++) ps.push(k % 5 == 0 ? 1 : 0); for (int k = 0; k < 16; k++) ps.push(r["matrix"][k].f());
  auto mm = docMerge({&a, &b}, obj({{"poses", ps}}), {});
  auto inf = mm->info(); printf("    Zusammengeführt: %lld Dreiecke, geschlossen %d, Grösse %.2f\n", (long long)inf["faces"].l(), inf["closed"].b(), inf["size"][0].d());
  CHECK_NEAR(inf["size"][0].d(), 40, 0.8);
}
TEST(markers_find_pose) {
  uint32_t seed = 3; auto rnd = [&] { seed = seed * 1664525u + 1013904223u; return ((seed >> 8) & 0xffff) / 65535.f - 0.5f; };
  std::vector<Vec3f> all; for (int i = 0; i < 26; i++) all.push_back(Vec3f(rnd() * 200, rnd() * 160, rnd() * 60));
  Pose T = Pose::Identity(); T.linear() = Eigen::AngleAxisf(2.1f, Vec3f(1, 0.4f, -0.7f).normalized()).toRotationMatrix(); T.translation() = Vec3f(80, -120, 33);
  std::vector<Vec3f> s, d;
  for (int i = 0; i < 17; i++) s.push_back(T.inverse() * all[i] + Vec3f(rnd(), rnd(), rnd()) * 0.2f);
  for (int i = 25; i >= 9; i--) d.push_back(all[i] + Vec3f(rnd(), rnd(), rnd()) * 0.2f);       // 8 gemeinsame
  auto r = matchMarkers(s, d);
  CHECK(r.ok); CHECK(r.common >= 8); CHECK((r.T.matrix() - T.matrix()).norm() < 0.6f);
  std::vector<Vec3f> x(all.begin(), all.begin() + 5), y(all.begin() + 12, all.begin() + 17);
  auto q = matchMarkers(x, y); CHECK(!q.ok || q.common <= 3);
}
TEST_MAIN()
