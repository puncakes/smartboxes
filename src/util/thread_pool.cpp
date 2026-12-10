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

void ThreadPool::runChunks(Job& job) {
    for (;;) {
        const size_t begin = job.next.fetch_add(job.chunk, std::memory_order_relaxed);
        if (begin >= job.n) break;
        const size_t end = std::min(begin + job.chunk, job.n);
        (*job.fn)(begin, end);
        if (job.done.fetch_add(end - begin, std::memory_order_acq_rel) + (end - begin) == job.n) {
            std::lock_guard<std::mutex> lk(_mutex); // pairs with the caller's wait
            _done.notify_all();
        }
    }
}

ThreadPool::Job* ThreadPool::acquire(unsigned long& epoch) {
    std::lock_guard<std::mutex> lk(_mutex);
    epoch = _epoch.load(std::memory_order_acquire);
    const size_t m = _jobs.size();
    for (size_t k = 0; k < m; ++k) {
        Job* job = _jobs[(_rr + k) % m];
        if (job->next.load(std::memory_order_relaxed) >= job->n) continue;
        job->inside.fetch_add(1, std::memory_order_relaxed);   // under _mutex: the owner can't drop it now
        _rr = (_rr + k + 1) % m;   // spread workers over the jobs
        return job;
    }
    return nullptr;
}

void ThreadPool::workerLoop() {
    for (;;) {
        if (_stop.load(std::memory_order_acquire)) return;
        unsigned long seen = 0;
        if (Job* job = acquire(seen)) {
            runChunks(*job);
            job->inside.fetch_sub(1, std::memory_order_release);
            continue;
        }
        // Nothing to take: wait for the next job.
        auto ready = [&] { return _stop.load(std::memory_order_acquire) ||
                                  _epoch.load(std::memory_order_acquire) != seen; };
        if (!spinFor(ready)) {
            std::unique_lock<std::mutex> lk(_mutex);
            _wake.wait(lk, ready);
        }
    }
}

void ThreadPool::parallelFor(size_t n, size_t grain, const std::function<void(size_t, size_t)>& fn) {
    if (n == 0) return;
    grain = std::max<size_t>(grain, 1);
    const size_t maxChunks = (n + grain - 1) / grain;

    // Serial fallback: no workers or too little work.
    if (_workers.empty() || maxChunks <= 1) {
        fn(0, n);
        return;
    }

    // Aim for a few chunks per thread for load balancing, but never below grain.
    const size_t threads = (size_t)threadCount();
    Job job;
    job.fn = &fn;
    job.n = n;
    job.chunk = std::max(grain, n / (threads * 4));
    {
        std::lock_guard<std::mutex> lk(_mutex);
        _jobs.push_back(&job);
        _epoch.fetch_add(1, std::memory_order_release);
    }
    _wake.notify_all();

    runChunks(job); // caller participates (in its own job only)

    auto finished = [&] { return job.done.load(std::memory_order_acquire) == n; };
    if (!spinFor(finished)) {
        std::unique_lock<std::mutex> lk(_mutex);
        _done.wait(lk, finished);
    }
    {
        std::lock_guard<std::mutex> lk(_mutex);
        _jobs.erase(std::find(_jobs.begin(), _jobs.end(), &job));
    }
    // A worker may still be on its way out of the job (its last, empty fetch).
    while (job.inside.load(std::memory_order_acquire) != 0) cpuRelax();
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
