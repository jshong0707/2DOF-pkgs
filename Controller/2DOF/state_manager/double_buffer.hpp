#pragma once

#include <array>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <utility>   // std::swap
#include <evl/clock.h>
#include <evl/mutex.h>

#include "ecat_data.hpp"

// RAII 락: 블로킹 락이므로 RT스레드에서는 절대 사용하지 말 것!
class ScopedLock {
private:
  struct evl_mutex* mutex_;
  bool locked_ = false;

public:
  explicit ScopedLock(evl_mutex* m) : mutex_(m) {
    // NOTE: 블로킹. RT 스레드에서 호출 금지!
    if (evl_lock_mutex(mutex_) != 0) {
      throw std::runtime_error("Failed to acquire mutex lock");
    }
    locked_ = true;
  }
  ~ScopedLock() {
    if (locked_) evl_unlock_mutex(mutex_);
  }

  ScopedLock(const ScopedLock&) = delete;
  ScopedLock& operator=(const ScopedLock&) = delete;
};

template <typename T>
class DoubleBuffer {
private:
  T buffer_a_{};
  T buffer_b_{};

  T* read_ptr_  = &buffer_a_;
  T* write_ptr_ = &buffer_b_;

  mutable struct evl_mutex mtx_{};
  bool is_inited_ = false;

  // RT/Non-RT 어디서든 안전하게 부를 수 있는 내부 헬퍼
  void ensure_inited_() const {
    if (!is_inited_) {
      // RT에서 throw는 피하고 싶다면 assert/log로 바꿔도 됨
      throw std::runtime_error("DoubleBuffer not initialized: call init() before use.");
    }
  }

public:
  DoubleBuffer() = default;

  // move/copy 금지(원한다면 안전성을 확인한 뒤 허용)
  DoubleBuffer(const DoubleBuffer&)            = delete;
  DoubleBuffer& operator=(const DoubleBuffer&) = delete;

  ~DoubleBuffer() {
    if (is_inited_) {
      // 모든 접근 스레드가 종료된 뒤에 파괴되어야 안전
      evl_close_mutex(&mtx_);
    }
  }

  // 스레드 생성 전에 반드시 한 번 호출할 것!
  void init() {
    if (is_inited_) return;

    char namebuf[64];
    std::snprintf(namebuf, sizeof(namebuf), "d_buffer_mtx_%p", static_cast<void*>(this));
    if (evl_new_mutex(&mtx_, "+%s", namebuf) < 0) {
      throw std::runtime_error("Failed to create double buffer mutex");
    }
    is_inited_ = true;
  }

  // === Writer API (Inference 스레드에서 사용) =====================

  // 백버퍼 포인터 획득(락 없음)
  T* get_write_buffer() {
    ensure_inited_();
    return write_ptr_;
  }

  // 쓰기 완료 후 프론트/백 교체(아주 짧은 블로킹 락)
  // → Inference(Non-RT)에서 호출: OK
  void publish() noexcept {
    if (!is_inited_) return;
    // 블로킹이지만 매우 짧음. RT에서 호출 금지!
    if (evl_lock_mutex(&mtx_) == 0) {
      std::swap(read_ptr_, write_ptr_);
      evl_unlock_mutex(&mtx_);
    } else {
      // 실패 시 조용히 스킵(Non-RT이므로 필요하면 로그 추가)
      // fprintf(stderr, "DoubleBuffer::publish lock failed\n");
    }
  }

  // === Reader API (RT 스레드에서 사용) ============================

  // 무블록 읽기: 락을 걸지 못하면 false 즉시 리턴.
  // 성공 시 out에 스냅샷을 복사하고 true.
  bool try_read(T& out) const noexcept {
    if (!is_inited_) return false;
    if (evl_trylock_mutex(const_cast<evl_mutex*>(&mtx_)) != 0) {
      return false; // 절대 대기하지 않음 → RT 주기 유지
    }
    out = *read_ptr_;                     // 값 복사(작을수록 좋음)
    evl_unlock_mutex(const_cast<evl_mutex*>(&mtx_));
    return true;
  }

  // (비권장) 블로킹 읽기: RT에서는 사용하지 말 것.
  // 필요 시 GUI/로깅 등 Non-RT 컨텍스트에서만 쓸 것.
  T read_blocking() const {
    ensure_inited_();
    ScopedLock lock(const_cast<evl_mutex*>(&mtx_)); // 블로킹
    return *read_ptr_;
  }
};
