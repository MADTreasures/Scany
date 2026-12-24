#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

#include "base/log.h"
#include "usb/transport.h"

namespace scany::usb {
namespace {
class UsbFs final : public Transport {
 public:
  explicit UsbFs(int fd) : fd_(fd) {
    uint32_t caps = 0;
    ioctl(fd_, USBDEVFS_GET_CAPABILITIES, &caps);
    LOGI("usbfs", "geöffnet, Fähigkeiten 0x%x", caps);
  }
  int control(uint8_t rt, uint8_t rq, uint16_t v, uint16_t i, void* data, int len, int timeoutMs) override {
    usbdevfs_ctrltransfer c{};
    c.bRequestType = rt;
    c.bRequest = rq;
    c.wValue = v;
    c.wIndex = i;
    c.wLength = (uint16_t)len;
    c.timeout = (uint32_t)timeoutMs;
    c.data = data;
    int r;
    do r = ioctl(fd_, USBDEVFS_CONTROL, &c); while (r < 0 && errno == EINTR);
    return r < 0 ? -errno : r;
  }
  int submit(Transfer* t) override {
    auto* u = (usbdevfs_urb*)t->impl;
    if (!u) t->impl = u = new usbdevfs_urb;
    memset(u, 0, sizeof *u);
    u->type = t->interrupt ? USBDEVFS_URB_TYPE_INTERRUPT : USBDEVFS_URB_TYPE_BULK;
    u->endpoint = t->endpoint;
    u->buffer = t->buf.data();
    u->buffer_length = (int)t->buf.size();
    u->usercontext = t;
    t->actual = t->status = 0;
    return ioctl(fd_, USBDEVFS_SUBMITURB, u) < 0 ? -errno : 0;
  }
  void cancel(Transfer* t) override {
    if (t->impl) ioctl(fd_, USBDEVFS_DISCARDURB, t->impl);
  }
  Transfer* reap(int timeoutMs, bool* gone) override {
    for (int round = 0; round < 2; round++) {
      usbdevfs_urb* u = nullptr;
      int r = ioctl(fd_, USBDEVFS_REAPURBNDELAY, &u);
      if (r == 0 && u) {
        auto* t = (Transfer*)u->usercontext;
        t->actual = u->actual_length;
        t->status = u->status;
        if (u->status == -ENODEV || u->status == -ESHUTDOWN) { if (gone) *gone = true; }
        return t;
      }
      if (r < 0 && errno == ENODEV) { if (gone) *gone = true; return nullptr; }
      if (round) break;
      pollfd p{fd_, POLLOUT, 0};
      int n = poll(&p, 1, timeoutMs);
      if (n <= 0) return nullptr;
      if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        // abgezogen: noch ausstehende URBs werden trotzdem zurückgegeben
        if (ioctl(fd_, USBDEVFS_REAPURBNDELAY, &u) == 0 && u) {
          auto* t = (Transfer*)u->usercontext;
          t->actual = u->actual_length;
          t->status = u->status ? u->status : -ENODEV;
          return t;
        }
        if (gone) *gone = true;
        return nullptr;
      }
    }
    return nullptr;
  }
  int clearHalt(uint8_t ep) override {
    unsigned e = ep;
    return ioctl(fd_, USBDEVFS_CLEAR_HALT, &e) < 0 ? -errno : 0;
  }
  int setInterface(int iface, int alt) override {
    usbdevfs_setinterface s{(unsigned)iface, (unsigned)alt};
    return ioctl(fd_, USBDEVFS_SETINTERFACE, &s) < 0 ? -errno : 0;
  }
  int resetDevice() override { return ioctl(fd_, USBDEVFS_RESET, 0) < 0 ? -errno : 0; }

 private:
  int fd_;
};
}  // namespace
std::unique_ptr<Transport> openUsbFs(int fd) { return std::make_unique<UsbFs>(fd); }
void freeTransferImpl(Transfer* t) { delete (usbdevfs_urb*)t->impl; t->impl = nullptr; }
}  // namespace scany::usb
