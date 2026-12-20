#include "eltronico/ControlCore.hpp"
#include <cassert>
#include <iostream>

int main()
{
  using namespace eltronico;
  Behavior mode;
  assert(parse_behavior("turn_left", mode) && mode == Behavior::TURN_LEFT);
  assert(parse_behavior("TURN_LEFT", mode) && mode == Behavior::TURN_LEFT);
  ControlCore original, turn;
  original.set_behavior(Behavior::TURN_LEFT);
  turn.set_behavior(Behavior::TURN_LEFT);
  Feedback fb;
  fb.joints_valid = true;
  assert(!turn.step(0.02, fb).valid);
  fb.imu_valid = fb.pose_valid = true;
  fb.joints_rad[FRONT_PITCH] = 4 * DEG;
  for (int i = 0; i < 1000; ++i) {
    fb.yaw_rad = 0.2 * std::sin(i * 0.02);
    fb.yaw_rate_rad_s = 0.2 * std::cos(i * 0.02);
    const auto a = original.step(0.02, fb);
    const auto b = turn.step(0.02, fb);
    assert(a.valid && b.valid && a.target_rad == b.target_rad);
    fb.joints_rad = a.target_rad;
  }
  fb.roll_rad = 13 * DEG;
  turn.step(0.02, fb);
  assert(turn.faulted() && turn.behavior() == Behavior::IDLE);
  assert(turn.set_behavior(Behavior::IDLE));
  std::cout << "OK: 1000 consignas repetibles de TURN_LEFT; proteccion de inclinacion conservada.\n";
}
