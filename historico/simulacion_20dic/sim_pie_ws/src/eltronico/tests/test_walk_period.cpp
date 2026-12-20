#include "eltronico/ControlCore.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

int main()
{
  using namespace eltronico;
  ControlCore baseline, faster;
  assert(baseline.walk_period() == 3.0);
  assert(!faster.set_walk_period(1.0));
  assert(!faster.set_walk_period(std::numeric_limits<double>::quiet_NaN()));
  assert(faster.set_walk_period(2.7));
  for (auto mode : {Behavior::WALK, Behavior::TURN_LEFT, Behavior::CLIMB}) {
    baseline.set_behavior(Behavior::IDLE);
    faster.set_behavior(Behavior::IDLE);
    baseline.set_behavior(mode);
    faster.set_behavior(mode);
    Feedback a, b;
    a.joints_valid = a.pose_valid = a.imu_valid = true;
    a.joints_rad[FRONT_PITCH] = 4 * DEG;
    b = a;
    bool different = false;
    for (int i = 0; i < 1000; ++i) {
      auto x = baseline.step(0.02, a);
      auto y = faster.step(0.02, b);
      assert(x.valid && y.valid && !baseline.faulted() && !faster.faulted());
      different |= x.target_rad != y.target_rad;
      for (std::size_t j = 0; j < FRONT_PITCH; ++j) {
        assert(std::abs(y.target_rad[j]-b.joints_rad[j]) <= 30*DEG*0.02+1e-12);
      }
      a.joints_rad = x.target_rad;
      b.joints_rad = y.target_rad;
    }
    assert(different == (mode == Behavior::WALK));
  }
  ControlCore core;
  core.set_behavior(Behavior::WALK);
  assert(core.set_walk_period(2.5));
  Feedback fb;
  fb.joints_valid = fb.pose_valid = fb.imu_valid = true;
  std::vector<JointArray> cmds;
  for (int i = 0; i < 750; ++i) {
    auto cmd = core.step(0.02, fb);
    assert(cmd.valid && !core.faulted());
    fb.joints_rad = cmd.target_rad;
    cmds.push_back(cmd.target_rad);
  }
  // El ciclo completo dura 125 ticks a 50 Hz, tras el transitorio.
  for (int i = 250; i < 625; ++i) {
    for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
      assert(std::abs(cmds[i][j]-cmds[i+125][j]) < 1e-9);
    }
  }
  assert(core.set_walk_period(3.0));
  auto cmd = core.step(0.02, fb);
  assert(cmd.valid);
  for (std::size_t j = 0; j < FRONT_PITCH; ++j) {
    assert(std::abs(cmd.target_rad[j]-fb.joints_rad[j]) <= 30*DEG*0.02+1e-12);
  }
  std::cout << "OK: periodo ajustable, periodicidad, limite y aislamiento de TURN_LEFT/CLIMB.\n";
}
