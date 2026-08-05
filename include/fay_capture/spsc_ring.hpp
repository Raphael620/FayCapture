#pragma once

#include <atomic>
#include <cstddef>
#include <vector>

namespace fay_capture {

// A bounded single-producer/single-consumer ring. Storage is allocated once
// during construction; push/pop never allocate and never block.
template <typename T>
class SpscRing {
public:
    explicit SpscRing(std::size_t usable_capacity)
        : buffer_(usable_capacity + 1U) {}

    SpscRing(const SpscRing&) = delete;
    SpscRing& operator=(const SpscRing&) = delete;

    bool push(const T& value) noexcept {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t next = increment(head);
        if (next == tail_.load(std::memory_order_acquire)) {
            return false;
        }
        buffer_[head] = value;
        head_.store(next, std::memory_order_release);
        return true;
    }

    bool pop(T& value) noexcept {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        value = buffer_[tail];
        tail_.store(increment(tail), std::memory_order_release);
        return true;
    }

    [[nodiscard]] std::size_t size_approx() const noexcept {
        const std::size_t head = head_.load(std::memory_order_acquire);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        return head >= tail ? head - tail : buffer_.size() - tail + head;
    }

    [[nodiscard]] std::size_t capacity() const noexcept {
        return buffer_.empty() ? 0U : buffer_.size() - 1U;
    }

private:
    [[nodiscard]] std::size_t increment(std::size_t value) const noexcept {
        ++value;
        return value == buffer_.size() ? 0U : value;
    }

    std::vector<T> buffer_;
    alignas(64) std::atomic<std::size_t> head_{0};
    alignas(64) std::atomic<std::size_t> tail_{0};
};

}  // namespace fay_capture

