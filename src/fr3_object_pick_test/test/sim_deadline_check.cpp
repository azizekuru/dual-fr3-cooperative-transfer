// Checks prism_test::SimDeadline with a manually driven simulation clock.
#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>
#include <rcl/time.h>
#include <rclcpp/clock.hpp>
#include "../src/sim_deadline.hpp"
using namespace std::chrono_literals;
namespace {
rclcpp::Clock::SharedPtr simClock() {
  auto clock=std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  if(rcl_enable_ros_time_override(clock->get_clock_handle())!=RCL_RET_OK) throw std::runtime_error("Cannot override clock");
  return clock;
}
void setSim(const rclcpp::Clock::SharedPtr & clock,double seconds) {
  if(rcl_set_ros_time_override(clock->get_clock_handle(),static_cast<rcl_time_point_value_t>(seconds*1e9))!=RCL_RET_OK)
    throw std::runtime_error("Cannot set simulation time");
}
// Runs for wall_s, advancing the simulation clock at rate x real time.
std::string run(const rclcpp::Clock::SharedPtr & clock,prism_test::SimDeadline & d,double wall_s,double rate,double & sim) {
  const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(wall_s);
  while(std::chrono::steady_clock::now()<end) {
    sim+=rate*0.01;if(rate>0.) setSim(clock,sim);
    if(const auto r=d.expired();!r.empty()) return r;
    std::this_thread::sleep_for(10ms);
  }
  return {};
}
void expect(bool ok,const char * what) {if(!ok) throw std::runtime_error(what);}
}
int main() {
  {  // Slow simulation (10% real time): wall budget passes, simulation budget does not.
    auto c=simClock();double sim=100.;setSim(c,sim);prism_test::SimDeadline d(c,0.3,0.3);
    expect(run(c,d,0.8,0.1,sim).empty(),"Slow but advancing simulation must not expire");
  }
  {  // Real-time simulation: expires once both clocks pass the budget.
    auto c=simClock();double sim=100.;setSim(c,sim);prism_test::SimDeadline d(c,0.3,0.3);
    const auto r=run(c,d,1.0,1.0,sim);
    expect(r.find("budget")!=std::string::npos,"Real-time simulation must expire on budget");
  }
  {  // Frozen simulation clock: expires as stalled.
    auto c=simClock();setSim(c,100.);double sim=100.;prism_test::SimDeadline d(c,60.,0.3);
    expect(run(c,d,1.0,0.,sim)=="simulation clock stalled","Frozen clock must expire as stalled");
  }
  {  // No clock message yet (time 0): also expires as stalled.
    auto c=simClock();double sim=0.;prism_test::SimDeadline d(c,60.,0.3);
    expect(run(c,d,1.0,0.,sim)=="simulation clock stalled","Missing clock must expire as stalled");
  }
  {  // check() reports the caller's message and the reason.
    auto c=simClock();prism_test::SimDeadline d(c,60.,0.);std::this_thread::sleep_for(20ms);
    try {d.check("Example timeout");expect(false,"check() must throw");}
    catch(const std::runtime_error & e) {expect(std::string(e.what())=="Example timeout (simulation clock stalled)","Wrong check() message");}
  }
}
