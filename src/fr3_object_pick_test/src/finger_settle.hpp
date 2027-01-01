#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>

namespace prism_test {
class FingerWindow {
  using Clock = std::chrono::steady_clock;
  using Times = std::array<Clock::time_point,2>;
  Times last_;
  std::array<double,2> anchor_{};
  Clock::time_point start_{};
  int samples_=0;
public:
  explicit FingerWindow(Clock::time_point now):last_{now,now} {}
  bool ready(Clock::time_point now, const Times & stamps, const std::array<double,2> & q,
             bool close, double half, double target) {
    using namespace std::chrono_literals;
    for(int j=0;j<2;++j) {
      if(now-stamps[j]>60ms || !std::isfinite(q[j]) ||
         !(close ? q[j]>half-.0015 && q[j]<half+.002 : std::abs(q[j]-target)<.001)) {
        samples_=0;
        return false;
      }
    }
    if(stamps[0]<=last_[0] || stamps[1]<=last_[1]) return false;
    if(stamps[0]-last_[0]>60ms || stamps[1]-last_[1]>60ms) samples_=0;
    last_=stamps;
    if(!samples_ || std::abs(q[0]-anchor_[0])>.00005 || std::abs(q[1]-anchor_[1])>.00005) {
      anchor_=q;
      start_=now;
      samples_=0;
    }
    return ++samples_>=4 && now-start_>=120ms;
  }
};

// Return with the feedback lock held for the original final checks.
inline bool waitForFingers(std::unique_lock<std::mutex> & lock, bool enabled,
                          const std::array<std::chrono::steady_clock::time_point,2> & stamps,
                          const std::array<double,2> & q, bool close, double half, double target,
                          std::chrono::milliseconds limit=std::chrono::milliseconds(500)) {
  using Clock=std::chrono::steady_clock;
  const auto begin=Clock::now(), deadline=begin+limit;
  FingerWindow window(begin);
  while(Clock::now()<deadline) {
    lock.unlock();
    std::this_thread::sleep_until(enabled ? std::min(deadline,Clock::now()+std::chrono::milliseconds(20)) : deadline);
    lock.lock();
    const auto now=Clock::now();
    if(enabled && now<deadline && window.ready(now,stamps,q,close,half,target)) return true;
  }
  return false;
}
}
