#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <vector>

namespace robot_sim {
// One submitting thread participates in every batch. Jobs must be independent
// and handle their own exceptions. Returning from parallel_for joins the batch.
class WorkerPool {
public:
    explicit WorkerPool(uint32_t count) {
        if (!count || count>64) throw std::invalid_argument("invalid worker count");
        threads_.reserve(count - 1);
        for (uint32_t i = 1; i < count; ++i) {
            try {
                threads_.emplace_back([this,i](std::stop_token stop) { worker(stop,i); });
            } catch (const std::system_error&) {
                break;
            }
        }
    }

    uint32_t size() const { return static_cast<uint32_t>(threads_.size()+1); }

    struct Trace {
        using Clock=std::chrono::steady_clock;
        struct alignas(64) Span { Clock::time_point begin, end; };
        Clock::time_point launch, joined;
        std::array<Span,64> spans;
    };
    template<class F> void parallel_for(size_t jobs, const F& job, Trace* trace=nullptr,bool guided=false) {
        if (jobs <= 1 || threads_.empty()) {
            if (trace) trace->launch=trace->spans[0].begin=Trace::Clock::now();
            for (size_t i=0; i<jobs; ++i) job(i);
            if (trace) trace->joined=trace->spans[0].end=Trace::Clock::now();
            return;
        }
        // Small chunks balance programs with different instruction budgets.
        const auto chunk=std::clamp(jobs/(8*size()),size_t{1},size_t{4});
        const auto bulk=std::clamp(jobs/(16*size()),size_t{1},size_t{16});
        const auto tail=std::min(jobs,2*bulk*size());
        alignas(64) std::atomic_size_t next{0};
        const std::function<void(uint32_t)> task = [&](uint32_t index) {
            if (trace) trace->spans[index].begin=Trace::Clock::now();
            for (;;) {
                // A stale estimate changes only the grain, never ownership.
                const auto grain=!guided ? chunk :
                    (next.load(std::memory_order_relaxed)<jobs-tail ? bulk : std::min(chunk,size_t{2}));
                const auto start=next.fetch_add(grain,std::memory_order_relaxed);
                if (start>=jobs) break;
                const auto end=std::min(start+grain,jobs);
                for (auto i=start; i<end; ++i) job(i);
            }
            if (trace) trace->spans[index].end=Trace::Clock::now();
        };
        if (trace) trace->launch=Trace::Clock::now();
        {
            std::lock_guard lock(mutex_);
            task_ = &task;
            outstanding_ = threads_.size();
            ++generation_;
        }
        ready_.notify_all();
        task(0);
        std::unique_lock lock(mutex_);
        done_.wait(lock, [&] { return !outstanding_; });
        if (trace) trace->joined=Trace::Clock::now();
    }

private:
    void worker(std::stop_token stop,uint32_t index) {
        uint64_t seen = 0;
        std::unique_lock lock(mutex_);
        while (ready_.wait(lock, stop, [&] { return generation_ != seen; })) {
            if (stop.stop_requested()) return;
            seen = generation_;
            const auto* task = task_;
            lock.unlock();
            (*task)(index);
            lock.lock();
            if (!--outstanding_) done_.notify_one();
        }
    }

    std::mutex mutex_;
    std::condition_variable_any ready_;
    std::condition_variable done_;
    uint64_t generation_ = 0;
    size_t outstanding_ = 0;
    const std::function<void(uint32_t)>* task_ = nullptr;
    std::vector<std::jthread> threads_;
};
}
