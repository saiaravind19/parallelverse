/**
 * @file step_pool.hpp
 * @brief StepPool: threads that step the worlds on the CPU.
 *
 * Used instead of Madrona's ThreadPoolExecutor::run(), which can lose a
 * wake-up and then sleep forever (a late worker can reset `workerWakeup`
 * after the next step has set it), and which copies every exported column in
 * and out on one thread each step.
 */
#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

namespace sim2d {

/**
 * @brief Runs a function once per item, on the calling thread and a few helpers.
 *
 * Not thread-safe: only one thread may call run(), and not from inside `fn`.
 */
class StepPool {
public:
    /// @param threads threads to use, counting the caller of run()
    explicit StepPool(int32_t threads)
    {
        for (int32_t i = 1; i < threads; i++) {
            helpers_.emplace_back([this]() { helperLoop(); });
        }
    }

    ~StepPool()
    {
        stop_.store(true, std::memory_order_relaxed);
        round_.fetch_add(1, std::memory_order_release);
        round_.notify_all();
        for (std::thread &t : helpers_) t.join();
    }

    StepPool(const StepPool &) = delete;
    StepPool &operator=(const StepPool &) = delete;

    /// Call `fn(data, i)` for every i in 0..count-1. Returns when all are done.
    void run(int32_t count, void (*fn)(void *, int32_t), void *data)
    {
        if (count <= 0) return;
        if (count == 1 || helpers_.empty()) {
            for (int32_t i = 0; i < count; i++) fn(data, i);
            return;
        }
        fn_ = fn;
        data_ = data;
        unfinished_.store(count, std::memory_order_relaxed);
        // From here on helpers can take items, also ones still awake from
        // the last run. Taking an item is what makes fn_ and data_ readable.
        remaining_.store(count, std::memory_order_release);

        // A new round number wakes sleeping helpers. A helper that is not
        // asleep yet sees that the number changed, so no wake-up is lost.
        round_.fetch_add(1, std::memory_order_release);
        if (count > (int32_t)helpers_.size()) {
            round_.notify_all();
        } else {
            for (int32_t i = 1; i < count; i++) round_.notify_one();
        }

        work();
        int32_t left;
        while ((left = unfinished_.load(std::memory_order_acquire)) != 0) {
            unfinished_.wait(left, std::memory_order_acquire);
        }
    }

private:
    /// Take items until none are left.
    void work()
    {
        int32_t r = remaining_.load(std::memory_order_relaxed);
        while (r > 0) {
            if (!remaining_.compare_exchange_weak(r, r - 1,
                    std::memory_order_acquire, std::memory_order_relaxed)) {
                continue;
            }
            fn_(data_, r - 1);
            if (unfinished_.fetch_sub(1, std::memory_order_acq_rel) == 1) {
                unfinished_.notify_one();
            }
            r = remaining_.load(std::memory_order_relaxed);
        }
    }

    void helperLoop()
    {
        uint32_t seen = 0;
        while (true) {
            round_.wait(seen, std::memory_order_acquire);
            seen = round_.load(std::memory_order_acquire);
            if (stop_.load(std::memory_order_relaxed)) return;
            work();
        }
    }

    std::vector<std::thread> helpers_;
    void (*fn_)(void *, int32_t) = nullptr;
    void *data_ = nullptr;
    alignas(64) std::atomic<uint32_t> round_ { 0 };      ///< +1 for every run()
    std::atomic<bool> stop_ { false };
    alignas(64) std::atomic<int32_t> remaining_ { 0 };   ///< items nobody has taken
    alignas(64) std::atomic<int32_t> unfinished_ { 0 };  ///< items not finished yet
};

}
