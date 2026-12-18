#include <atomic>
#include <thread>
#include <vector>
#include <stdexcept>
#include "../src/table_gate_latch.hpp"
int main() {
  prism::TableGateLatch latch;
  if(latch.granted())throw std::runtime_error("Gate starts ungranted");
  std::atomic<int> accepted{0};std::vector<std::thread> workers;
  for(int i=0;i<8;++i)workers.emplace_back([&]{if(latch.grant())++accepted;});
  for(auto & t:workers)t.join();
  if(accepted!=1 || !latch.granted())throw std::runtime_error("Gate must be one-shot under contention");
  latch.close();if(latch.granted() || latch.grant())throw std::runtime_error("Closed gate accepted stale permit");
  prism::TableGateLatch fresh;
  if(fresh.granted())throw std::runtime_error("New task inherited previous permit");
  fresh.close();if(fresh.grant())throw std::runtime_error("Cancelled task accepted late permit");
}
