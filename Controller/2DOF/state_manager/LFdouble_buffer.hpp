// lf_double_buffer.hpp
#pragma once
#include <atomic>
#include <cstdint>
#include <type_traits>

template <typename T>
class LFDoubleBuffer {
  static_assert(std::is_trivially_copyable<T>::value,
                "T must be trivially copyable for lock-free DB.");
public:
  LFDoubleBuffer() : seq_(0), front_(0) {}

  // Writer: 백버퍼 포인터를 얻어 채운 뒤 publish()
  T* begin_write() {
    int back = 1 - front_.load(std::memory_order_relaxed);
    return &buf_[back];
  }
  void publish() {
    // even=stable, odd=writing
    uint32_t s = seq_.load(std::memory_order_relaxed);
    seq_.store(s + 1, std::memory_order_release);      // begin (odd)
    int back = 1 - front_.load(std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    front_.store(back, std::memory_order_release);     // swap
    std::atomic_thread_fence(std::memory_order_release);
    seq_.store(s + 2, std::memory_order_release);      // end (even)
  }

  // Reader: 절대 블록 없음. 성공 시 true, 실패 시 이전 값 유지하면 됨
  bool read(T& out) const {
    uint32_t s1 = seq_.load(std::memory_order_acquire);
    if (s1 & 1) return false;                          // writer in progress
    int f = front_.load(std::memory_order_acquire);
    out = buf_[f];                                     // 스냅샷 복사
    std::atomic_thread_fence(std::memory_order_acquire);
    uint32_t s2 = seq_.load(std::memory_order_acquire);
    return (s1 == s2);                                 // 중간에 바뀌었는지 체크
  }

private:
  alignas(64) T buf_[2];
  alignas(64) std::atomic<uint32_t> seq_;
  alignas(64) std::atomic<int>      front_;
};
