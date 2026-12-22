// Auswertung der USB-Rohdeskriptoren (Konfiguration, UVC-, HID-Schnittstellen).
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>
namespace scany::usb {
enum class Fmt : int { Unknown = 0, Grey, Y10, Y14, Y16, Mjpg, Yuyv };
const char* fmtName(Fmt f);
struct FrameMode { Fmt fmt; int formatIndex, frameIndex, w, h; std::vector<uint32_t> intervals; /*100 ns*/ uint32_t maxBuf = 0; };
struct ExtUnit { int id = 0; std::array<uint8_t, 16> guid{}; int numControls = 0; };
struct VideoControl { int iface = -1; int bcdUvc = 0x0110; std::vector<int> vsIfaces; int cameraTerminal = 0, processingUnit = 0; uint32_t ctControls = 0, puControls = 0; std::vector<ExtUnit> xus; std::string name; };
struct VideoStreaming { int iface = -1; uint8_t endpoint = 0; int maxPacket = 0; bool bulk = true; std::vector<FrameMode> modes; };
struct HidIface { int iface = -1; uint8_t endpoint = 0; int maxPacket = 0, interval = 1; };
struct DeviceDesc {
  uint16_t vid = 0, pid = 0, bcdUsb = 0, bcdDevice = 0;
  int maxPowerMa = 0;
  std::vector<int> interfaces;
  std::vector<VideoControl> vcs;
  std::vector<VideoStreaming> vss;
  std::vector<HidIface> hids;
  const VideoControl* vc(int iface) const { for (auto& v : vcs) if (v.iface == iface) return &v; return nullptr; }
  const VideoStreaming* vs(int iface) const { for (auto& v : vss) if (v.iface == iface) return &v; return nullptr; }
  const VideoControl* vcOf(int vsIface) const { for (auto& v : vcs) for (int i : v.vsIfaces) if (i == vsIface) return &v; return nullptr; }
  std::string summary() const;
};
DeviceDesc parseDescriptors(const uint8_t* d, size_t n);   // wirft scany::Error bei unbrauchbaren Daten
}  // namespace scany::usb
