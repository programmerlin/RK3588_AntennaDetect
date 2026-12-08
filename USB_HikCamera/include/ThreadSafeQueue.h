#pragma once
#include <atomic>
#include <queue>
#include <mutex>
#include <condition_variable>

template<typename T>
class ThreadSafeQueue {
public:
    // 阻塞式弹出，直到队列非空
    T pop() 
    {
        std::unique_lock<std::mutex> lock(mutex_);
        cond_.wait(lock, [this]{ return !queue_.empty(); });
        T val = queue_.front();
        queue_.pop();
        return val;
    }

    // 非阻塞尝试弹出（可选）
    bool try_pop(T& val) 
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) return false;
        val = queue_.front();
        queue_.pop();
        return true;
    }

    bool wait_pop(T& val, const std::atomic<bool>& running)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        cond_.wait(lock, [this, &running] { return !running || !queue_.empty(); });
        if (!running)
            return false;
        val = queue_.front();
        queue_.pop();
        return true;
    }

    void wake_waiters()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        cond_.notify_all();
    }

    // 压入元素
    void push(T val) 
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            queue_.push(std::move(val));
        }
        cond_.notify_one(); // 通知等待的消费者
    }

    bool empty() const 
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable cond_;
    std::queue<T> queue_;
};
