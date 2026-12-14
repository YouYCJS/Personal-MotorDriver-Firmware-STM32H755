#pragma once
/*
 * shared/ringbuffer.h  –  Lock-free single-producer / single-consumer (SPSC)
 *                          ring buffer using C++11 atomics.
 *
 * Suitable for the RX-thread → processing-thread pipeline.
 * SIZE must be a power of two.
 */

#include <atomic>
#include <cstddef>
#include <cstring>
#include <optional>

template<typename T, size_t SIZE>
class RingBuffer {
    static_assert((SIZE & (SIZE - 1)) == 0, "SIZE must be a power of two");
    static constexpr size_t MASK = SIZE - 1;

public:
    RingBuffer() noexcept : head_(0), tail_(0) {}

    /** Push one item (producer side). Returns false if full. */
    bool push(const T &item) noexcept {
        const size_t h = head_.load(std::memory_order_relaxed);
        const size_t next = (h + 1) & MASK;
        if (next == tail_.load(std::memory_order_acquire))
            return false;   /* full */
        buf_[h] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    /** Pop one item (consumer side). Returns empty optional if empty. */
    std::optional<T> pop() noexcept {
        const size_t t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire))
            return std::nullopt;   /* empty */
        T item = buf_[t];
        tail_.store((t + 1) & MASK, std::memory_order_release);
        return item;
    }

    bool empty() const noexcept {
        return tail_.load(std::memory_order_acquire) ==
               head_.load(std::memory_order_acquire);
    }

    size_t size() const noexcept {
        size_t h = head_.load(std::memory_order_acquire);
        size_t t = tail_.load(std::memory_order_acquire);
        return (h - t) & MASK;
    }

private:
    T                     buf_[SIZE];
    std::atomic<size_t>   head_;
    alignas(64) std::atomic<size_t> tail_; /* separate cache line */
};
