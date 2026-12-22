#include "base/parallel.h"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>
#include <memory>
#include <exception>

namespace scany {
namespace {
struct Job {
  const std::function<void(size_t, size_t)>* fn;
  size_t n, block;
  std::atomic<size_t> next{0};
  std::atomic<int> active{0};
  std::exception_ptr err;
  std::mutex errMu;
  void run() {
    for (;;) {
      size_t a = next.fetch_add(block);
      if (a >= n) break;
      try {
        (*fn)(a, std::min(n, a + block));
      } catch (...) {
        std::lock_guard<std::mutex> l(errMu);
        if (!err) err = std::current_exception();
        next = n;
      }
    }
  }
};
thread_local bool tlInside = false;
int gWanted = 0;

struct Pool {
  std::vector<std::thread> threads;
  std::mutex mu;
  std::condition_variable cv, done;
  std::vector<std::shared_ptr<Job>> jobs;  // mehrere gleichzeitige Aufrufer erlaubt
  bool stop = false;
  int n;
  Pool() {
    int hw = (int)std::thread::hardware_concurrency();
    n = gWanted > 0 ? gWanted : std::clamp(hw, 1, 8);
    for (int i = 0; i < n - 1; i++) threads.emplace_back([this] { loop(); });
  }
  ~Pool() {
    { std::lock_guard<std::mutex> l(mu); stop = true; }
    cv.notify_all();
    for (auto& t : threads) t.join();
  }
  void loop() {
    tlInside = true;
    std::unique_lock<std::mutex> l(mu);
    for (;;) {
      std::shared_ptr<Job> j;
      cv.wait(l, [&] {
        if (stop) return true;
        for (auto& k : jobs) if (k->next < k->n) { j = k; return true; }
        return false;
      });
      if (stop) return;
      j->active++;
      l.unlock();
      j->run();
      l.lock();
      if (--j->active == 0) done.notify_all();
    }
  }
  void run(size_t cnt, size_t grain, const std::function<void(size_t, size_t)>& fn) {
    auto j = std::make_shared<Job>();
    j->fn = &fn;
    j->n = cnt;
    j->block = std::max<size_t>(std::max<size_t>(grain, 1), cnt / (n * 8) + 1);
    { std::lock_guard<std::mutex> l(mu); jobs.push_back(j); }
    cv.notify_all();
    tlInside = true;
    j->run();
    tlInside = false;
    {
      std::unique_lock<std::mutex> l(mu);
      jobs.erase(std::find(jobs.begin(), jobs.end(), j));
      done.wait(l, [&] { return j->active == 0; });
    }
    if (j->err) std::rethrow_exception(j->err);
  }
};
Pool& pool() { static Pool* p = new Pool; return *p; }  // bewusst nie zerstört (Prozessende)
}  // namespace

void setThreadCount(int n) { gWanted = n; }
int threadCount() { return pool().n; }
void parallelRange(size_t n, size_t grain, const std::function<void(size_t, size_t)>& fn) {
  if (!n) return;
  if (tlInside || n <= grain || pool().n == 1) { fn(0, n); return; }
  pool().run(n, grain, fn);
}
}  // namespace scany
