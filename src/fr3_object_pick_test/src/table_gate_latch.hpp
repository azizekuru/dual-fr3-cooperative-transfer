#pragma once
#include <mutex>

namespace prism {
// One process/task-scoped permit. Replayed or late calls cannot reopen it.
class TableGateLatch {
public:
  bool grant() {std::lock_guard<std::mutex> lock(mutex_);if(!open_ || granted_) return false;granted_=true;return true;}
  bool granted() {std::lock_guard<std::mutex> lock(mutex_);return open_ && granted_;}
  void close() {std::lock_guard<std::mutex> lock(mutex_);open_=false;}
private:
  std::mutex mutex_;
  bool open_=true,granted_=false;
};
}
