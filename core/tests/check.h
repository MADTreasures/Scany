// Minimalistische Testhilfe ohne Abhängigkeiten.
#pragma once
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>
namespace chk {
struct T { const char* name; std::function<void()> fn; };
inline std::vector<T>& all() { static std::vector<T> v; return v; }
inline int& fails() { static int f = 0; return f; }
struct Reg { Reg(const char* n, std::function<void()> f) { all().push_back({n, f}); } };
}  // namespace chk
#define TEST(name) static void name(); static chk::Reg reg_##name(#name, name); static void name()
#define CHECK(c) do { if (!(c)) { chk::fails()++; printf("  FEHLER %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_NEAR(a, b, eps) do { double a_ = (a), b_ = (b); if (!(std::fabs(a_ - b_) <= (eps))) { chk::fails()++; \
  printf("  FEHLER %s:%d: %s = %.9g, erwartet %.9g +- %g\n", __FILE__, __LINE__, #a, a_, b_, (double)(eps)); } } while (0)
#define TEST_MAIN() int main(int argc, char** argv) { int ran = 0; for (auto& t : chk::all()) { \
  if (argc > 1 && std::string(t.name).find(argv[1]) == std::string::npos) { continue; } ran++; \
  int before = chk::fails(); auto t0 = std::chrono::steady_clock::now(); \
  try { t.fn(); } catch (const std::exception& e) { chk::fails()++; printf("  AUSNAHME in %s: %s\n", t.name, e.what()); } \
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); \
  printf("%s %s (%.0f ms)\n", chk::fails() == before ? "ok    " : "FEHLER", t.name, ms); } \
  printf("%d Tests, %d Fehler\n", ran, chk::fails()); return chk::fails() || !ran; }
