#include "base/log.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <deque>
#include <mutex>
#ifdef __ANDROID__
#include <android/log.h>
#endif

namespace scany {
namespace {
std::mutex mu;
std::deque<std::string> ring;
uint64_t firstNo = 0;
constexpr size_t kMax = 4000;
}  // namespace

void logf(LogLevel l, const char* tag, const char* fmt, ...) {
  char msg[1200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(msg, sizeof msg, fmt, ap);
  va_end(ap);
  timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  tm t;
  localtime_r(&ts.tv_sec, &t);
  char line[1300];
  snprintf(line, sizeof line, "%02d:%02d:%02d.%03d %c %s: %s", t.tm_hour, t.tm_min, t.tm_sec, (int)(ts.tv_nsec / 1000000),
           "DIWE"[(int)l], tag, msg);
#ifdef __ANDROID__
  static const int prio[] = {ANDROID_LOG_DEBUG, ANDROID_LOG_INFO, ANDROID_LOG_WARN, ANDROID_LOG_ERROR};
  __android_log_write(prio[(int)l], (std::string("Scany/") + tag).c_str(), msg);
#else
  if (l >= LogLevel::Warn) fprintf(stderr, "%s\n", line);
#endif
  std::lock_guard<std::mutex> g(mu);
  ring.emplace_back(line);
  if (ring.size() > kMax) { ring.pop_front(); firstNo++; }
}
std::vector<std::string> logLines(uint64_t since, uint64_t* next) {
  std::lock_guard<std::mutex> g(mu);
  std::vector<std::string> out;
  for (uint64_t i = std::max(since, firstNo); i < firstNo + ring.size(); i++) out.push_back(ring[i - firstNo]);
  if (next) *next = firstNo + ring.size();
  return out;
}
void logClear() {
  std::lock_guard<std::mutex> g(mu);
  firstNo += ring.size();
  ring.clear();
}
}  // namespace scany
