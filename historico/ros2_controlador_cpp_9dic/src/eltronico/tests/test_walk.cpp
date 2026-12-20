#include "eltronico/ControlCore.hpp"
#include <cassert>
#include <iostream>
int main() {
  using namespace eltronico;
  Behavior b;
  assert(parse_behavior("walk", b) && b == Behavior::WALK);
  assert(parse_behavior("WALK", b) && b == Behavior::WALK);
  assert(!parse_behavior("turn_right", b));
  ControlCore walk, left;
  walk.set_behavior(Behavior::WALK);
  left.set_behavior(Behavior::TURN_LEFT);
  Feedback fb;
  fb.joints_valid = true;
  assert(!walk.step(0.02, fb).valid);
  fb.imu_valid = fb.pose_valid = true;
  fb.joints_rad[FRONT_PITCH] = 4 * DEG;
  bool different = false;
  for (int i = 0; i < 1000; ++i) {
    fb.yaw_rad = 0.3 * std::sin(i * 0.02);
    fb.yaw_rate_rad_s = 0.3 * std::cos(i * 0.02);
    const auto a = walk.step(0.02, fb), c = left.step(0.02, fb);
    assert(a.valid && c.valid);
    assert(std::abs(a.target_rad[FRONT_PITCH] - 4*DEG) < 1e-12);
    different |= std::abs(a.target_rad[HIP_LEFT] - c.target_rad[HIP_LEFT]) > 1e-6;
    fb.joints_rad = a.target_rad;
  }
  assert(different);
  fb.roll_rad = 13 * DEG;
  walk.step(0.02, fb);
  assert(walk.faulted() && walk.behavior() == Behavior::IDLE);
  std::cout << "OK: WALK con corrector de rumbo, palanca y proteccion conservados.\n";
}
