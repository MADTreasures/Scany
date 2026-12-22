// Einfacher Thread-Pool mit parallelFor. Verschachtelte Aufrufe laufen seriell im aufrufenden Thread.
#pragma once
#include <cstddef>
#include <functional>

namespace scany {
int threadCount();
void setThreadCount(int n);  // vor dem ersten parallelFor aufrufen; 0 = automatisch
/// fn(begin, end) wird für disjunkte Teilbereiche aufgerufen. grain = minimale Blockgröße.
void parallelRange(size_t n, size_t grain, const std::function<void(size_t, size_t)>& fn);
template <class Fn>
void parallelFor(size_t n, size_t grain, Fn&& fn) {
  parallelRange(n, grain, [&](size_t a, size_t b) { for (size_t i = a; i < b; i++) fn(i); });
}
}  // namespace scany
