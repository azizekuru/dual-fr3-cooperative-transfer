#pragma once

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <rclcpp/clock.hpp>

namespace prism_test {
// Time budget for a wait that is paced by the simulation.
//
// Robots, sensors and permits progress in simulated time. On a slow machine a
// fixed wall-clock limit therefore expires while the work is still progressing
// normally. A SimDeadline expires only when BOTH the wall clock and the
// simulation clock have advanced past the budget. A simulation clock that does
// not advance for stall_s wall seconds also expires, so a frozen or crashed
// simulator still ends the wait. With a real-time simulation this behaves like
// the former wall-clock limit.
class SimDeadline {
public:
  using Wall=std::chrono::steady_clock;

  SimDeadline(rclcpp::Clock::SharedPtr clock,double budget_s,double stall_s=120.)
  : clock_(std::move(clock)),budget_(budget_s),stall_(stall_s),wall_start_(Wall::now()),advanced_(wall_start_)
  {sample(wall_start_);}

  // Empty while the wait may continue, otherwise why it expired.
  std::string expired() {
    const auto now=Wall::now();sample(now);
    if(seconds(now-advanced_)>stall_) return "simulation clock stalled";
    if(seconds(now-wall_start_)>budget_ && simElapsed()>budget_) return "wall and simulation time budget exceeded";
    return {};
  }
  // Throws "<what> (<reason>)" once the deadline has expired.
  void check(const std::string & what) {
    const auto reason=expired();
    if(!reason.empty()) throw std::runtime_error(what+" ("+reason+")");
  }
  double simElapsed() const {return sim_start_<0. ? 0. : sim_last_-sim_start_;}

private:
  static double seconds(Wall::duration d) {return std::chrono::duration<double>(d).count();}
  void sample(Wall::time_point now) {
    const double sim=clock_->now().seconds();
    if(sim<=0.) return;  // no /clock message received yet
    if(sim_start_<0.) {sim_start_=sim_last_=sim;advanced_=now;}
    else if(sim>sim_last_) {sim_last_=sim;advanced_=now;}
  }

  rclcpp::Clock::SharedPtr clock_;
  double budget_,stall_;
  Wall::time_point wall_start_,advanced_;
  double sim_start_=-1.,sim_last_=-1.;
};
}
