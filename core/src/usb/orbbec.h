// Orbbec-Herstellerprotokoll (UVC Extension Unit 4), das Creality in der Otter-/Ferret-/Raptor-Reihe verwendet.
// Protokollwissen aus CR-BYOB (NickLD, MIT), tribuutscan (MIT), Open3DScan (MIT/Apache-2.0) und OrbbecSDK v2 (MIT).
#pragma once
#include <array>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "usb/transport.h"
namespace scany::usb {

enum Prop : uint32_t {
  PropIrMirror = 18, PropIrRightMirror = 112,   // nur gelesen (Diagnose); die Bildlage bestimmt die App aus den Bildern
  PropEmitter = 3, PropSync = 5, PropStrobe = 151, PropIrFlood = 157, PropRingLed = 164, PropButtonLed = 183, PropFillLight = 192, PropLaserEnable = 239,
  PropColorAe = 2000, PropGyroOn = 2019, PropAccelOn = 2020, PropGyroOdr = 2021, PropAccelOdr = 2022, PropGyroRange = 2023, PropAccelRange = 2024,
  PropIrAe = 2025, PropIrExposure = 2026, PropIrGain = 2027,
};
enum StructId : uint32_t {
  StructVersion = 1000, StructTemperature = 1003, StructDepthMode = 1043,
  ListModes = 4034, ListProfiles = 4035, ListDepthCalib = 4026, ListCameraParams = 4027, ListD2C = 4024,
  ListImuCalib = 4036, ListRectify = 4037, ListDualCamera0 = 4045, ListDualCamera1 = 4046, ListDualCamera2 = 4047, ListIrTransform = 4059, ListModesV2 = 4077,
};

struct PropValue { int cur = 0, max = 0, min = 0, def = 0, step = 1; };
struct DeviceVersion { std::string firmware, hardware, sdk, depthChip, systemChip, serial, name; };
struct DepthMode { std::array<uint8_t, 16> checksum{}; std::string name; uint32_t option = 0; std::vector<uint8_t> raw; bool isDefault() const { return option & 8; } };
struct Intrinsics { float fx = 0, fy = 0, cx = 0, cy = 0; int w = 0, h = 0; };
struct CameraParam { Intrinsics depth, color; float dDist[8]{}, cDist[8]{}; /*k1..k6,p1,p2*/ float R[9]{1, 0, 0, 0, 1, 0, 0, 0, 1}; float T[3]{}; };
struct DepthCalib { uint32_t mode = 0; float baseline = 0, z0 = 0, focal = 0, unit = 0, dispOffset = 0; int invalidDisp = 0; };
struct D2CProfile { int cw, ch, dw, dh, align, record; float scale; int crop[4]; };

/// Synchroner Befehlskanal. Alle Aufrufe sind threadsicher; Rückgabe/Status statt Ausnahmen.
class OrbbecXu {
 public:
  OrbbecXu(Transport& t, int vcIface, int unit) : t_(t), iface_(vcIface), unit_(unit) {}
  /// Statuscode: 0 ok, 1 ungültig, 2 nicht unterstützt, 3 beschäftigt, 4 verboten, 6 nicht gefunden, <0 = USB-Fehler (-errno)
  int request(uint16_t op, const std::vector<uint8_t>& payload, std::vector<uint8_t>* reply, int timeoutMs = 400);
  std::optional<PropValue> getProp(uint32_t id);
  int setProp(uint32_t id, int32_t value);
  std::optional<std::vector<uint8_t>> getStruct(uint32_t id);
  std::optional<std::vector<uint8_t>> getStructV11(uint32_t id, uint16_t* ver = nullptr);
  std::optional<std::vector<uint8_t>> readList(uint32_t id, uint16_t* cmdVer = nullptr);
  /// Rohdaten über die ältere Befehlsfolge 17/18/19 (so liest die Originalsoftware u. a. die Liste 4035). Nur lesend.
  std::optional<std::vector<uint8_t>> readRaw(uint32_t id, int* status = nullptr);
  /// Liest einen Bereich des Kalibrierspeichers (nur lesend, nur für das Diagnosepaket). Leer, wenn der Scanner ablehnt.
  std::optional<std::vector<uint8_t>> readFlash(uint32_t addr, uint32_t bytes, int* status = nullptr);

  std::optional<DeviceVersion> version();
  std::vector<DepthMode> depthModes();
  std::string currentDepthMode();
  int setDepthMode(const DepthMode& m);
  std::vector<DepthCalib> depthCalib();
  std::vector<CameraParam> cameraParams();
  std::vector<D2CProfile> d2cProfiles();
  uint64_t errors() const { return errors_; }

 private:
  int xuSet(int sel, const uint8_t* d, int n);
  int xuGet(int sel, uint8_t* d, int n);
  Transport& t_;
  int iface_, unit_;
  std::mutex mu_;
  uint16_t reqId_ = 0;
  uint64_t errors_ = 0;
};

// reine Auswertung (auch für Tests)
std::vector<DepthMode> parseModeList(const std::vector<uint8_t>& d);
std::vector<DepthCalib> parseDepthCalib(const std::vector<uint8_t>& d);
std::vector<CameraParam> parseCameraParams(const std::vector<uint8_t>& d);
std::vector<D2CProfile> parseD2C(const std::vector<uint8_t>& d);
DeviceVersion parseVersion(const std::vector<uint8_t>& d);
}  // namespace scany::usb
