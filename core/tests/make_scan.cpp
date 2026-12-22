// Zeichnet mit dem emulierten Scanner einen Rundgang auf (frames.bin + scan.json) – Eingabe für die Tests der App-Logik.
#define SCANY_NO_MAIN
#include "test_recon.cpp"
int main(int argc, char** argv) {
  if (argc < 2) { puts("make_scan <Ordner>"); return 2; }
  auto t = std::make_unique<MockOtter>(); MockOtter* m = t.get(); setCalibration(*m);
  auto desc = otterDescriptors(); desc[2] = 0x10; desc[3] = 2;
  FactoryCalib fc; fc.depth = parseDepthCalib(m->depthCalib); fc.cameras = parseCameraParams(m->cameraParams); fc.profiles = parseD2C(m->d2c);
  RigModel rig = buildRig(fc, 640, 400, 1280, 720);
  const int n = 120; auto fr = renderOrbit(rig, chipLaw(rig, Fmt::Y14), n, 360, true); std::atomic<int> cur{0};
  m->makeFrame = [&](int ep, uint32_t, int, int) -> Bytes { return ep == 0x81 ? fr[cur].y14 : ep == 0x82 ? Bytes(640 * 400, 120) : fr[cur].jpg; };
  ScannerSession s("");
  s.attach(std::move(t), parseDescriptors(desc.data(), desc.size()), desc);
  s.command("configure", Json::parse(R"({"mode":"object","size":"small","fps":15,"color":true})"));
  s.command("preview.start", Json()); for (int i = 0; i < 100 && s.status()["coverage"].d() < 0.02; i++) usleep(30000);
  mkdir(argv[1], 0775);
  Json j = Json::object(); j["dir"] = std::string(argv[1]); s.command("scan.start", j); step(s, 2);
  for (int i = 1; i < n; i++) { cur = i; step(s); }
  step(s, 3); printf("%s\n", s.command("scan.stop", Json()).dump().c_str());
}
