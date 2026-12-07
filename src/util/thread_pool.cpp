#include "util/thread_pool.h"

#include <algorithm>
#include <chrono>
#include <memory>

#if defined(__APPLE__)
#include <sys/sysctl.h>
#endif

namespace mech {

// Per-step jobs are tiny (~0.1 ms for a whole population), comparable to the
// cost of waking a sleeping thread. Both workers and the caller therefore spin
// for a short while before falling back to blocking on a condition variable.
static constexpr auto kSpin = std::chrono::microseconds(200);

static inline void cpuRelax() {
#if defined(__aarch64__) || defined(__arm64__)
    __asm__ __volatile__("yield");
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#else
    std::this_thread::yield();
#endif
}

template <class Pred>
static bool spinFor(Pred done) {
    const auto until = std::chrono::steady_clock::now() + kSpin;
    for (int i = 0;; ++i) {
        if (done()) return true;
        cpuRelax();
        if ((i & 63) == 63 && std::chrono::steady_clock::now() >= until) return false;
    }
}

ThreadPool::ThreadPool(int threadCount) {
    const int workers = std::max(0, threadCount - 1);
    _workers.reserve(workers);
    for (int i = 0; i < workers; ++i)
        _workers.emplace_back([this] { workerLoop(); });
}

ThreadPool::~ThreadPool() {
    {
        std::lock_guard<std::mutex> lk(_mutex);
        _stop.store(true);
    }
    _wake.notify_all();
    for (auto& t : _workers) t.join();
}

void ThreadPool::runChunks() {
    for (;;) {
        const size_t begin = _next.fetch_add(_chunk, std::memory_order_relaxed);
        if (begin >= _n) break;
        (*_fn)(begin, std::min(begin + _chunk, _n));
    }
}

void ThreadPool::workerLoop() {
    unsigned long seen = 0;
    for (;;) {
        auto ready = [&] { return _stop.load(std::memory_order_acquire) ||
                                  _jobId.load(std::memory_order_acquire) != seen; };
        if (!spinFor(ready)) {
            std::unique_lock<std::mutex> lk(_mutex);
            _wake.wait(lk, ready);
        }
        if (_stop.load(std::memory_order_acquire)) return;
        seen = _jobId.load(std::memory_order_acquire);
        runChunks();
        if (_busy.fetch_sub(1, std::memory_order_acq_rel) == 1) {
            std::lock_guard<std::mutex> lk(_mutex); // pairs with the caller's wait
            _done.notify_one();
        }
    }
}

void ThreadPool::parallelFor(size_t n, size_t grain, const std::function<void(size_t, size_t)>& fn) {
    if (n == 0) return;
    grain = std::max<size_t>(grain, 1);
    const size_t maxChunks = (n + grain - 1) / grain;

    // Serial fallback: no workers, too little work, or a job is already running
    // (nested call from inside a chunk, or another thread using the pool).
    std::unique_lock<std::mutex> submit(_submitMutex, std::try_to_lock);
    if (_workers.empty() || maxChunks <= 1 || !submit.owns_lock()) {
        fn(0, n);
        return;
    }

    // Aim for a few chunks per thread for load balancing, but never below grain.
    const size_t threads = (size_t)threadCount();
    const size_t target = std::max(grain, n / (threads * 4));
    {
        std::lock_guard<std::mutex> lk(_mutex);
        _fn = &fn;
        _n = n;
        _chunk = target;
        _next.store(0, std::memory_order_relaxed);
        _busy.store((int)_workers.size(), std::memory_order_relaxed);
        _jobId.fetch_add(1, std::memory_order_release); // publishes the fields above
    }
    _wake.notify_all();

    runChunks(); // caller participates

    auto finished = [&] { return _busy.load(std::memory_order_acquire) == 0; };
    if (!spinFor(finished)) {
        std::unique_lock<std::mutex> lk(_mutex);
        _done.wait(lk, finished);
    }
    _fn = nullptr;
}

// ---------------------------------------------------------------------------
// Shared instance
// ---------------------------------------------------------------------------

static int g_sharedThreads = 0; // 0 = default
static std::unique_ptr<ThreadPool> g_shared;
static std::once_flag g_sharedOnce;

int ThreadPool::defaultThreadCount() {
#if defined(__APPLE__)
    int perf = 0;
    size_t len = sizeof(perf);
    if (sysctlbyname("hw.perflevel0.physicalcpu", &perf, &len, nullptr, 0) == 0 && perf > 0)
        return perf;
#endif
    const unsigned hc = std::thread::hardware_concurrency();
    return hc ? (int)hc : 1;
}

void ThreadPool::setSharedThreadCount(int n) { g_sharedThreads = std::max(1, n); }

int ThreadPool::sharedThreadCount() {
    return g_sharedThreads > 0 ? g_sharedThreads : defaultThreadCount();
}

ThreadPool& ThreadPool::shared() {
    std::call_once(g_sharedOnce, [] { g_shared = std::make_unique<ThreadPool>(sharedThreadCount()); });
    return *g_shared;
}

} // namespace mech
