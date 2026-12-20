#include "eltronico/ControlCore.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

int main()
{
  using namespace eltronico;
  Behavior mode;
  assert(parse_behavior("turn_right", mode) && mode == Behavior::TURN_RIGHT);
  assert(parse_behavior("TURN_RIGHT", mode) && mode == Behavior::TURN_RIGHT);
  assert(to_string(mode) == std::string("TURN_RIGHT"));
  assert(is_walk_behavior(mode));

  ControlCore left, right;
  assert(left.set_behavior(Behavior::TURN_LEFT));
  assert(right.set_behavior(Behavior::TURN_RIGHT));
  Feedback left_fb, right_fb;
  left_fb.joints_valid = left_fb.imu_valid = left_fb.pose_valid = true;
  right_fb = left_fb;
  left_fb.joints_rad[FRONT_PITCH] = 4.0 * DEG;
  right_fb.joints_rad[FRONT_PITCH] = 4.0 * DEG;

  bool distinct = false;
  constexpr double dt = 0.02;
  for (int i = 0; i < 600; ++i) {
    left_fb.yaw_rad = right_fb.yaw_rad = 0.2 * std::sin(i * dt);
    left_fb.yaw_rate_rad_s = right_fb.yaw_rate_rad_s = 0.2 * std::cos(i * dt);
    const auto left_cmd = left.step(dt, left_fb);
    const auto right_cmd = right.step(dt, right_fb);
    assert(left_cmd.valid && right_cmd.valid);
    assert(!left.faulted() && !right.faulted());
    assert(std::abs(left_cmd.target_rad[HIP_LEFT] -
        right_cmd.target_rad[HIP_RIGHT]) < 1e-12);
    assert(std::abs(left_cmd.target_rad[KNEE_LEFT] -
        right_cmd.target_rad[KNEE_RIGHT]) < 1e-12);
    assert(std::abs(left_cmd.target_rad[HIP_RIGHT] -
        right_cmd.target_rad[HIP_LEFT]) < 1e-12);
    assert(std::abs(left_cmd.target_rad[KNEE_RIGHT] -
        right_cmd.target_rad[KNEE_LEFT]) < 1e-12);
    assert(std::abs(left_cmd.target_rad[FRONT_PITCH] -
        right_cmd.target_rad[FRONT_PITCH]) < 1e-12);
    distinct |= std::abs(left_cmd.target_rad[HIP_LEFT] -
        right_cmd.target_rad[HIP_LEFT]) > 1e-6;
    left_fb.joints_rad = left_cmd.target_rad;
    right_fb.joints_rad = right_cmd.target_rad;
  }
  assert(distinct);
  assert(left_fb.joints_rad[FRONT_PITCH] == 0.0);
  assert(right_fb.joints_rad[FRONT_PITCH] == 0.0);
  std::cout << "OK: TURN_RIGHT es el espejo de TURN_LEFT y conserva sus protecciones.\n";
}
