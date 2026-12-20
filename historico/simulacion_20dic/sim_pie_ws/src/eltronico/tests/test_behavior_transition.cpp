#include "eltronico/ControlCore.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

using namespace eltronico;

void return_to_initial_pose(ControlCore & core, Feedback & fb, const JointArray & initial)
{
  assert(core.returning_to_initial_pose());
  for (int i = 0; i < 1000 && core.returning_to_initial_pose(); ++i) {
    const auto previous = fb.joints_rad;
    const auto cmd = core.step(0.02, fb);
    assert(cmd.valid);
    for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
      assert(std::abs(wrap(cmd.target_rad[j] - previous[j])) <= 30.0 * DEG * 0.02 + 1e-12);
    }
    if (core.returning_to_initial_pose()) {
      assert(cmd.detail == "Regresando a la postura articular inicial");
    }
    fb.joints_rad = cmd.target_rad;
  }
  assert(!core.returning_to_initial_pose());
  for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
    assert(std::abs(wrap(fb.joints_rad[i] - initial[i])) <= DEG);
  }
}

int main()
{
  constexpr double dt = 0.02;
  const JointArray initial{{0.1, 0.2, -0.1, -0.2, 0.3}};
  ControlCore core;
  Feedback fb;
  fb.joints_valid = fb.imu_valid = fb.pose_valid = true;
  fb.joints_rad = initial;

  assert(core.set_behavior(Behavior::WALK));
  auto cmd = core.step(dt, fb);
  assert(cmd.valid && !core.returning_to_initial_pose());

  bool left_walk_initial_pose = false;
  for (int i = 0; i < 300; ++i) {
    cmd = core.step(dt, fb);
    assert(cmd.valid);
    fb.joints_rad = cmd.target_rad;
    for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
      left_walk_initial_pose |=
        std::abs(wrap(fb.joints_rad[i] - initial[i])) > 2.0 * DEG;
    }
  }
  assert(left_walk_initial_pose);

  assert(core.set_behavior(Behavior::TURN_LEFT));
  return_to_initial_pose(core, fb, initial);
  cmd = core.step(dt, fb);
  assert(cmd.valid && cmd.detail == "Giro izquierdo experimental");

  assert(core.set_behavior(Behavior::IDLE));
  return_to_initial_pose(core, fb, initial);
  cmd = core.step(dt, fb);
  assert(cmd.valid && core.behavior() == Behavior::IDLE);
  std::cout << "OK: cada cambio de comportamiento retorna primero a la pose inicial.\n";
}
