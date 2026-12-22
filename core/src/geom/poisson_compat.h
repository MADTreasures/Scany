// Ersatz für zwei Hilfsdateien von PoissonRecon, per Include-Wächter ausgetauscht (die Bibliothek selbst bleibt unverändert).
// Vor allen PoissonRecon-Dateien einbinden; nur für poisson_mesh.cpp.
#pragma once
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include "base/parallel.h"

// MultiThreading.h (gleiche Schnittstelle):
// das Original startet je Schleife neue Threads (std::async), was bei zehntausenden kurzen Schleifen den Löser ausbremst.
#define MULTI_THREADING_INCLUDED
namespace PoissonRecon {
struct ThreadPool {
  enum ParallelType { ASYNC, NONE };
  enum ScheduleType { STATIC, DYNAMIC };
  static inline const std::vector<std::string> ParallelNames{"async", "none"}, ScheduleNames{"static", "dynamic"};
  static inline ParallelType ParallelizationType = NONE;
  static inline ScheduleType Schedule = DYNAMIC;
  static inline size_t ChunkSize = 128;
  static inline unsigned Threads = 1;
  static unsigned int NumThreads() { return Threads; }

  // fn(thread, i): 'thread' ist unter gleichzeitig laufenden Aufrufen eindeutig und < NumThreads()
  static void ParallelFor(size_t begin, size_t end, const std::function<void(unsigned int, size_t)>& fn, unsigned int threads = Threads,
                          ParallelType type = ParallelizationType, ScheduleType = Schedule, size_t chunk = ChunkSize) {
    if (begin >= end) return;
    size_t range = end - begin;
    if (type == NONE || threads <= 1 || range == 1) { for (size_t i = begin; i < end; i++) fn(0, i); return; }
    if (range <= chunk * (threads - 1)) chunk = (range + threads - 1) / threads;
    std::atomic<size_t> next{begin};
    scany::parallelRange(threads, 1, [&](size_t a, size_t b) {
      for (size_t t = a; t < b; t++)
        for (size_t s; (s = next.fetch_add(chunk)) < end;)
          for (size_t i = s, e = std::min(end, s + chunk); i < e; i++) fn((unsigned)t, i);
    });
  }
  template <typename... Fn>
  static void ParallelSections(const Fn&... f) {
    std::function<void()> fs[] = {std::function<void()>(std::cref(f))...};
    if (ParallelizationType == NONE) { for (auto& g : fs) g(); return; }
    scany::parallelRange(sizeof...(Fn), 1, [&](size_t a, size_t b) { for (size_t i = a; i < b; i++) fs[i](); });
  }
};
}  // namespace PoissonRecon

// MyMiscellany.h: benötigt sys/timeb.h (fehlt in Android) und startet einen Speicher-Messthread, den hier niemand braucht.
#define MY_MISCELLANY_INCLUDED
#include "Array.h"
#include "MyAtomic.h"
#define SetTempDirectory(tempDir, sz) (void)0
namespace PoissonRecon {
inline double Time() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
struct Timer {
  double t0 = Time();
  double cpuTime() const { return 0; }
  double wallTime() const { return Time() - t0; }
  std::string operator()(bool, unsigned int = 1) const { return std::to_string(wallTime()); }
  friend std::ostream& operator<<(std::ostream& os, const Timer& t) { return os << t.wallTime(); }
};
inline void FSync(FILE* f) { fsync(fileno(f)); }
struct MemoryInfo {
  static size_t Usage() { return 0; }
  static int PeakMemoryUsageMB() { return 0; }
};
struct Profiler {
  explicit Profiler(unsigned int = 0) {}
  void reset() {}
  std::string operator()(bool = true) const { return {}; }
  friend std::ostream& operator<<(std::ostream& os, const Profiler&) { return os; }
};
}  // namespace PoissonRecon
