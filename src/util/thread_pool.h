#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace mech {

// Minimal fork-join pool for data-parallel loops.
// parallelFor() splits [0, n) into chunks of at least `grain` items, runs them on
// the workers *and* the calling thread, and returns when all chunks are done.
// One job at a time; nested/concurrent calls fall back to running serially.
class ThreadPool {
public:
    // threadCount = total threads including the caller (1 = everything serial).
    explicit ThreadPool(int threadCount);
    ~ThreadPool();
    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    int threadCount() const { return (int)_workers.size() + 1; }

    void parallelFor(size_t n, size_t grain, const std::function<void(size_t, size_t)>& fn);

    // Process-wide pool. Size defaults to defaultThreadCount(); call
    // setSharedThreadCount() before first use (e.g. from --threads) to override.
    static ThreadPool& shared();
    static void setSharedThreadCount(int n);
    static int sharedThreadCount();
    // Performance cores on Apple Silicon, else hardware_concurrency().
    static int defaultThreadCount();

private:
    void workerLoop();
    void runChunks();

    std::vector<std::thread> _workers;
    std::mutex _mutex;
    std::condition_variable _wake;
    std::condition_variable _done;
    std::mutex _submitMutex;

    // Current job. Fields are written before _jobId is bumped (release), and
    // workers read them after observing the new _jobId (acquire).
    const std::function<void(size_t, size_t)>* _fn = nullptr;
    size_t _n = 0;
    size_t _chunk = 1;
    std::atomic<size_t> _next{0};
    std::atomic<int> _busy{0};             // workers still on the current job
    std::atomic<unsigned long> _jobId{0};
    std::atomic<bool> _stop{false};
};

} // namespace mech
