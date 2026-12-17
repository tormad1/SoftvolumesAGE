#pragma once

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace softvolume::detail {

//fixed lane worker pool for parallel loops across animation, skin, and multi region fits
//https://en.wikipedia.org/wiki/Thread_pool
class LanePool {
public:
    static LanePool &instance() {
        static LanePool pool;
        return pool;
    }

    int laneCount() const { return static_cast<int>(workers.size()) + 1; }

    template<class Fn> void run(int count, Fn &&fn) {
        if (count <= 1 || workers.empty() || inWorker) {
            for (int i = 0; i < count; ++i) fn(i);
            return;
        }

        std::unique_lock<std::mutex> runLock(runMutex);
        std::atomic<int> nextIdx{0};
        std::atomic<int> remaining{static_cast<int>(workers.size())};
        std::function<void()> task = [&]() {
            inWorker = true;
            while (true) {
                int i = nextIdx.fetch_add(1, std::memory_order_relaxed);
                if (i >= count) break;
                fn(i);
            }
            inWorker = false;
        };

        {
            std::lock_guard<std::mutex> lk(mtx);
            activeTask = &task;
            activeRem = &remaining;
            epoch++;
        }
        cv.notify_all();

        //main thread participates as lane 0, mark inWorker so nested parallelFor calls wont deadlock runMutex
        bool prevWorker = inWorker;
        inWorker = true;
        try {
            while (true) {
                int i = nextIdx.fetch_add(1, std::memory_order_relaxed);
                if (i >= count) break;
                fn(i);
            }
        } catch (...) {
            inWorker = prevWorker;
            std::unique_lock<std::mutex> lk(mtx);
            doneCv.notify_all();
            doneCv.wait(lk, [&]() { return remaining.load(std::memory_order_acquire) == 0; });
            activeTask = nullptr;
            activeRem = nullptr;
            throw;
        }
        inWorker = prevWorker;

        std::unique_lock<std::mutex> lk(mtx);
        doneCv.wait(lk, [&]() { return remaining.load(std::memory_order_acquire) == 0; });
        activeTask = nullptr;
        activeRem = nullptr;
    }

private:
    LanePool() {
        unsigned int hw = std::thread::hardware_concurrency();
        int total = static_cast<int>(std::clamp(hw == 0 ? 4u : hw, 1u, 8u));
        for (int i = 1; i < total; ++i) {
            workers.emplace_back([this]() { workerLoop(); });
        }
    }

    ~LanePool() {
        {
            std::lock_guard<std::mutex> lk(mtx);
            stopping = true;
            epoch++;
        }
        cv.notify_all();
        for (auto &t : workers) {
            if (t.joinable()) t.join();
        }
    }

    void workerLoop() {
        uint64_t seenEpoch = 0;
        while (true) {
            std::function<void()> *job = nullptr;
            std::atomic<int> *rem = nullptr;
            {
                std::unique_lock<std::mutex> lk(mtx);
                cv.wait(lk, [&]() { return stopping || epoch != seenEpoch; });
                if (stopping) return;
                seenEpoch = epoch;
                job = activeTask;
                rem = activeRem;
            }
            if (job) (*job)();
            if (rem && rem->fetch_sub(1, std::memory_order_acq_rel) == 1) {
                std::lock_guard<std::mutex> lk(mtx);
                doneCv.notify_one();
            }
        }
    }

    std::mutex runMutex;
    std::mutex mtx;
    std::condition_variable cv;
    std::condition_variable doneCv;
    std::vector<std::thread> workers;
    std::function<void()> *activeTask = nullptr;
    std::atomic<int> *activeRem = nullptr;
    uint64_t epoch = 0;
    bool stopping = false;
    static inline thread_local bool inWorker = false;
};

template<class Fn> inline void parallelFor(int count, Fn &&fn) {
    LanePool::instance().run(count, std::forward<Fn>(fn));
}

}
