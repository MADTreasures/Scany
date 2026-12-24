// USB-Transport: abstrahiert usbfs, damit der komplette Treiber auch ohne Hardware testbar ist.
#pragma once
#include <cstdint>
#include <memory>
#include <vector>
namespace scany::usb {

struct Transfer {
  uint8_t endpoint = 0;
  std::vector<uint8_t> buf;
  int actual = 0;
  int status = 0;          // 0 = ok, sonst -errno
  void* user = nullptr;
  bool interrupt = false;  // Interrupt- statt Bulk-Endpunkt
  void* impl = nullptr;    // vom Transport verwaltet
};

class Transport {
 public:
  virtual ~Transport() = default;
  /// Control-Transfer auf Endpunkt 0. Rückgabe: übertragene Bytes oder -errno.
  virtual int control(uint8_t requestType, uint8_t request, uint16_t value, uint16_t index, void* data, int len, int timeoutMs) = 0;
  virtual int submit(Transfer* t) = 0;                 // 0 oder -errno
  virtual void cancel(Transfer* t) = 0;
  /// Nächster abgeschlossener Transfer; nullptr bei Zeitüberschreitung. *gone = Gerät getrennt.
  virtual Transfer* reap(int timeoutMs, bool* gone) = 0;
  virtual int clearHalt(uint8_t endpoint) = 0;
  virtual int setInterface(int iface, int alt) = 0;
  /// Anschluss des Geräts zurücksetzen (wie Aus- und Einstecken auf Protokollebene). 0 oder -errno.
  virtual int resetDevice() { return -38; }
  virtual int maxPacket(uint8_t endpoint) const { return 1024; }
};

/// Linux/Android usbfs über einen bereits geöffneten Dateideskriptor (UsbDeviceConnection.getFileDescriptor()).
/// Die Schnittstellen müssen bereits beansprucht sein (claimInterface). Der fd wird nicht geschlossen.
std::unique_ptr<Transport> openUsbFs(int fd);

}  // namespace scany::usb
