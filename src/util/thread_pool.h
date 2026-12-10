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
// Several threads may call it at once (editor training sessions each step their
// own runner): every call is a job, and idle workers take chunks from any job
// that still has some. A caller only works on its own job, so nested calls
// (from inside a chunk) also make progress.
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
    // One parallelFor call. Lives on the caller's stack: the caller removes it
    // from _jobs and waits until no worker is inside it before returning.
    struct Job {
        const std::function<void(size_t, size_t)>* fn = nullptr;
        size_t n = 0;
        size_t chunk = 1;
        std::atomic<size_t> next{0};   // first item not handed out yet
        std::atomic<size_t> done{0};   // items finished
        std::atomic<int> inside{0};    // workers currently working on it
    };

    void workerLoop();
    // Runs chunks of `job` until none are left to hand out.
    void runChunks(Job& job);
    // A job with chunks left (round-robin), with `inside` taken; null if none.
    // `epoch` receives the job epoch seen at the scan (caller holds no lock).
    Job* acquire(unsigned long& epoch);

    std::vector<std::thread> _workers;
    std::mutex _mutex;                 // guards _jobs, _rr; pairs with the condition variables
    std::condition_variable _wake;     // workers: a job was added (or stop)
    std::condition_variable _done;     // callers: some job finished
    std::vector<Job*> _jobs;           // running jobs
    size_t _rr = 0;                    // round-robin start for acquire()
    std::atomic<unsigned long> _epoch{0};   // bumped when a job is added
    std::atomic<bool> _stop{false};
};

} // namespace mech
