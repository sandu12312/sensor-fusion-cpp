#pragma once
#include <queue>
#include <mutex>
#include <condition_variable>
#include <atomic>

// Producer-consumer queue.  Producers call push(), consumer calls pop().
// When all producers are done, call set_done() so the consumer exits cleanly.
template<typename T>
class ThreadSafeQueue {
public:
    void push(T item) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            queue_.push(std::move(item));
        }
        cv_.notify_one();
    }

    // Blocks until an item is available or the queue is done.
    // Returns false only when done==true AND queue is empty.
    bool pop(T& item) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return !queue_.empty() || done_; });
        if (queue_.empty()) return false;
        item = std::move(queue_.front());
        queue_.pop();
        return true;
    }

    void set_done() {
        done_ = true;
        cv_.notify_all();
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

private:
    std::queue<T>           queue_;
    mutable std::mutex      mutex_;
    std::condition_variable cv_;
    std::atomic<bool>       done_{false};
};
