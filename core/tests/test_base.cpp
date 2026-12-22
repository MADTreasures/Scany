#include "check.h"
#include <atomic>
#include "base/parallel.h"
#include "base/types.h"
using namespace scany;
TEST(parallel_sums) {
  std::atomic<long> s{0};
  parallelFor(100000, 16, [&](size_t i) { s += (long)i; });
  CHECK(s == 4999950000L);
}
TEST(parallel_nested_and_exceptions) {
  std::atomic<int> n{0};
  parallelFor(64, 1, [&](size_t) { parallelFor(64, 1, [&](size_t) { n++; }); });
  CHECK(n == 4096);
  bool thrown = false;
  try { parallelFor(1000, 1, [&](size_t i) { if (i == 500) throw Error("x"); }); } catch (const Error&) { thrown = true; }
  CHECK(thrown);
}
TEST_MAIN()
