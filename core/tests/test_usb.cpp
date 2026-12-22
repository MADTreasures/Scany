#include "check.h"
#include "mock_otter.h"
using namespace mock;

TEST(descriptors_otter) {
  auto b = otterDescriptors();
  auto d = parseDescriptors(b.data(), b.size());
  CHECK(d.vid == 0x2BC5 && d.pid == 0x06DA && d.bcdUsb == 0x0320);
  CHECK(findModel(d.vid, d.pid) != nullptr);
  CHECK(d.vcs.size() == 3 && d.vss.size() == 3 && d.hids.size() == 1);
  CHECK(d.vss[0].endpoint == 0x81 && d.vss[1].endpoint == 0x82 && d.vss[2].endpoint == 0x83 && d.hids[0].endpoint == 0x85);
  CHECK(d.vss[0].modes.size() == 11 && d.vss[2].modes.size() == 2);
  CHECK(d.vss[0].modes[2].fmt == Fmt::Y14 && d.vss[0].modes[2].w == 1280 && d.vss[0].modes[2].intervals.size() == 5);
  CHECK(d.vcs[0].xus.size() == 1 && d.vcs[0].xus[0].id == 4);
  CHECK(d.maxPowerMa == 896);
  // abgeschnittene / zufällig beschädigte Daten dürfen nie abstürzen
  for (size_t n = 0; n < b.size(); n += 7) { try { parseDescriptors(b.data(), n); } catch (const Error&) {} }
  srand(1);
  for (int k = 0; k < 2000; k++) { auto c = b; for (int i = 0; i < 6; i++) c[rand() % c.size()] = (uint8_t)rand(); try { parseDescriptors(c.data(), c.size()); } catch (const Error&) {} }
}

static std::unique_ptr<Otter> makeOtter(MockOtter*& m) {
  auto t = std::make_unique<MockOtter>();
  m = t.get();
  setCalibration(*m);
  auto b = otterDescriptors();
  return std::make_unique<Otter>(std::move(t), parseDescriptors(b.data(), b.size()));
}

TEST(identify_modes_calibration) {
  MockOtter* m; auto o = makeOtter(m);
  o->identify();
  CHECK(o->version().firmware == "1.2.2");
  CHECK(o->version().depthChip == "MX6600");
  CHECK(o->modes().size() == 4);
  CHECK(o->currentMode() == "Close_range_mode Default");
  CHECK(o->modes()[0].isDefault());
  CHECK(!o->selectMode("Close_range", "Default"));
  CHECK(o->selectMode("Long_range", "Binocular"));
  CHECK(o->currentMode() == "Long_range_mode Binocular" && m->modeSwitches == 1);
  auto f = o->readCalibration();
  CHECK(f.valid() && f.depth.size() == 1 && f.profiles.size() == 1);
  CHECK_NEAR(f.depth[0].baseline, 30, 1e-6);
  CHECK_NEAR(f.cameras[0].T[0], 14, 1e-6);
  CHECK(f.profiles[0].crop[1] == -40);
  CHECK(m->forbidden.empty());
  auto* c = o->control("irExposure");
  CHECK(c && c->min == 120 && c->max == 14000);
  CHECK(o->setControl("irExposure", 99999) && o->readControl("irExposure") == 14000);
  CHECK(o->setControl("fillLight", 3) && m->props[192] == 3);
}

static Bytes y14Frame(uint32_t n) {     // 1280x800, Muster zum Prüfen jedes Bytes
  Bytes b(1280 * 800 * 14 / 8);
  for (size_t i = 0; i < b.size(); i++) b[i] = (uint8_t)(i * 31 + n * 7 + (i >> 9));
  return b;
}

TEST(streams_deliver_exact_frames) {
  MockOtter* m; auto o = makeOtter(m);
  o->identify();
  m->makeFrame = [](int ep, uint32_t n, int fmt, int frm) -> Bytes {
    if (ep == 0x81) return y14Frame(n);
    if (ep == 0x82) return Bytes(1280 * 800, (uint8_t)n);
    Bytes j(50000 + n * 13 % 9000, (uint8_t)n); j[0] = 0xFF; j[1] = 0xD8; return j;
  };
  std::atomic<int> cnt[3]{}, wrong{0};
  StreamPlan p;
  p.depth = UvcStream::choose(o->desc().vss[0], {Fmt::Y14, Fmt::Y10}, 1280, 800, 30);
  p.ir = UvcStream::choose(o->desc().vss[1], {Fmt::Grey}, 1280, 800, 30);
  p.color = UvcStream::choose(o->desc().vss[2], {Fmt::Mjpg}, 1280, 720, 30);
  CHECK(p.depth.fmt == Fmt::Y14);
  uint32_t last = 0;
  o->start(p, [&](StreamId s, FramePtr f) {
    cnt[(int)s]++;
    if (s == StreamId::Depth) {
      uint8_t n = (uint8_t)((f->data[0]) * 183);  // 7^-1 mod 256 = 183
      auto e = y14Frame(n);
      if (f->size != e.size() || memcmp(e.data(), f->data.data(), e.size())) wrong++;
      if (last && f->pts - last != 33333) wrong++;      // Geräteuhr; f->t darf sich anfangs mit der Ankunftszeit einpendeln
      last = f->pts;
    }
    if (s == StreamId::Ir && (f->size != 1280 * 800 || f->data[77] != f->data[1023999])) wrong++;
  });
  CHECK(m->props[3] == 1);
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  CHECK(o->stats(StreamId::Depth).fps > 24);
  o->stop();
  CHECK(!o->streaming() && m->haltClears >= 3 && m->props[3] == 0);
  printf("    Bilder: %d %d %d, falsch %d\n", (int)cnt[0], (int)cnt[1], (int)cnt[2], (int)wrong);
  CHECK(cnt[0] > 35 && cnt[1] > 35 && cnt[2] > 35 && wrong == 0);
}

TEST(broken_payloads_are_dropped) {
  MockOtter* m; auto o = makeOtter(m);
  o->identify();
  m->makeFrame = [](int ep, uint32_t n, int, int) -> Bytes { return ep == 0x82 ? Bytes(640 * 400, (uint8_t)n) : Bytes(); };
  m->tamper = [](int, uint32_t n, Bytes& p, bool last) {
    if (n % 8 == 3 && last) p[1] &= ~2;                  // EOF fehlt -> Bildwechsel über FID, Bild bleibt gültig
    if (n % 8 == 5 && last) p[1] |= 0x40;                // Fehlerbit
    if (n % 8 == 7 && !last) p.resize(200);              // verlorene Daten
  };
  std::atomic<int> good{0}, wrong{0};
  StreamPlan p;
  p.ir = UvcStream::choose(o->desc().vss[1], {Fmt::Grey}, 640, 400, 30);
  o->start(p, [&](StreamId, FramePtr f) { good++; if (f->size != 640 * 400 || f->data[0] % 8 == 5 || f->data[0] % 8 == 7 || f->data[0] != f->data[255999]) wrong++; });
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));
  auto s = o->stats(StreamId::Ir);
  o->stop();
  printf("    gut %d, verworfen %d, falsch %d\n", (int)good, (int)s.bad, (int)wrong);
  CHECK(good > 20 && s.bad >= 5 && wrong == 0);
}

TEST(imu_buttons_and_unplug) {
  MockOtter* m; auto o = makeOtter(m);
  o->identify();
  std::vector<ImuSample> got; std::vector<ButtonEvent> btn; std::mutex mu;
  o->startImu([&](const ImuSample* s, int n) { std::lock_guard<std::mutex> l(mu); got.insert(got.end(), s, s + n); },
              [&](const ButtonEvent& e) { std::lock_guard<std::mutex> l(mu); btn.push_back(e); });
  CHECK(m->props[2019] == 1 && m->props[2020] == 1 && m->props[2021] == 8);
  for (int k = 0; k < 20; k++) {
    Bytes r(248, 0); r[0] = 1; r[1] = 7; r[2] = 24; r[3] = 2;
    for (int g = 0; g < 2; g++) {
      uint8_t* p = &r[8 + 24 * g];
      auto w16 = [&](int o, int v) { p[o] = (uint8_t)v; p[o + 1] = (uint8_t)(v >> 8); };
      w16(6, 8192); w16(8, 3277);       // 1 g in z, 100 °/s um x
      uint64_t t = 1000000ull + (k * 2 + g) * 5000; memcpy(p + 16, &t, 8);
    }
    m->sendHid(r);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  Bytes b(248, 0); b[0] = 2; b[8] = 0x21; b[9] = 0x43; b[12] = 7; b[16] = 1; b[18] = 1;
  m->sendHid(b); m->sendHid(b);         // gleiche Folgenummer: nur ein Ereignis
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  {
    std::lock_guard<std::mutex> l(mu);
    CHECK(got.size() == 40 && btn.size() == 1 && btn[0].code == 1);
    if (got.size() == 40) { CHECK_NEAR(got[5].accel.z(), 9.80665, 1e-3); CHECK_NEAR(got[5].gyro.x(), 100 * M_PI / 180, 1e-3); CHECK_NEAR(got[9].t - got[5].t, 0.02, 2e-3); }
  }
  // Abziehen während des Betriebs
  m->makeFrame = [](int ep, uint32_t n, int, int) -> Bytes { return Bytes(1280 * 800, (uint8_t)n); };
  StreamPlan p; p.ir = UvcStream::choose(o->desc().vss[1], {Fmt::Grey}, 1280, 800, 30);
  o->start(p, [](StreamId, FramePtr) {});
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  m->unplug();
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  CHECK(o->gone());
  double t0 = nowSec(); o->stop(); o.reset();
  CHECK(nowSec() - t0 < 1.0);
}
TEST_MAIN()
