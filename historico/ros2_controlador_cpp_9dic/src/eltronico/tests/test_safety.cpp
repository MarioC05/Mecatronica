#include "eltronico/ControlCore.hpp"
#include <cassert>
#include <iostream>
#include <limits>

using namespace eltronico;

Feedback valid_feedback()
{
  Feedback fb;
  fb.joints_valid = fb.imu_valid = fb.pose_valid = true;
  return fb;
}

void reach_retract(ControlCore & core, Feedback & fb)
{
  assert(core.set_behavior(Behavior::CLIMB));
  fb.both_casters_above_step = true;
  fb.supports_valid = fb.caster_left_on_step = fb.caster_right_on_step = true;
  for (int i = 0; i < 30 && core.climb_phase() != ClimbPhase::RETRACT_FRONT; ++i) {
    assert(core.step(0.02, fb).valid);
  }
  assert(core.climb_phase() == ClimbPhase::RETRACT_FRONT);
}

void reach_advance(ControlCore & core, Feedback & fb)
{
  reach_retract(core, fb);
  fb.joints_rad[FRONT_PITCH] = PI / 2.0;
  for (int i = 0; i < 20 && core.climb_phase() != ClimbPhase::ADVANCE; ++i) {
    assert(core.step(0.02, fb).valid);
  }
  assert(core.climb_phase() == ClimbPhase::ADVANCE);
}

int main()
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  {
    ControlCore core;
    auto fb = valid_feedback();
    fb.joints_rad[HIP_LEFT] = nan;
    assert(!core.step(0.02, fb).valid && core.faulted());
  }
  {
    ControlCore core;
    auto fb = valid_feedback();
    fb.joints_rad[HIP_LEFT] = 0.3;
    const auto previous = core.step(0.02, fb);
    fb.joints_rad[HIP_LEFT] = nan;
    auto cmd = core.step(0.02, fb);
    assert(core.faulted() && cmd.valid && cmd.target_rad == previous.target_rad);
  }
  {
    ControlCore core;
    auto fb = valid_feedback();
    assert(core.set_behavior(Behavior::WALK));
    for (int i = 0; i < 150; ++i) fb.joints_rad = core.step(0.02, fb).target_rad;
    fb.imu_valid = false;
    fb.joints_rad[HIP_LEFT] = 1.0;
    auto cmd = core.step(0.02, fb);
    assert(core.faulted() && cmd.valid && cmd.target_rad == fb.joints_rad);
    fb.imu_valid = true;
    assert(!core.set_behavior(Behavior::WALK));
    assert(core.step(0.02, fb).target_rad == cmd.target_rad);
    assert(core.set_behavior(Behavior::IDLE));
    assert(core.set_behavior(Behavior::WALK));
    cmd = core.step(0.02, fb);
    assert(cmd.valid && !core.faulted());
    for (std::size_t j = 0; j < FRONT_PITCH; ++j) {
      assert(std::abs(cmd.target_rad[j] - fb.joints_rad[j]) <= 30 * DEG * 0.02 + 1e-12);
    }
    assert(core.interrupt("clock reset", fb).valid && core.faulted());
  }
  {
    ControlCore core;
    auto fb = valid_feedback();
    assert(core.set_behavior(Behavior::WALK));
    for (int i = 0; i < 750 && !core.faulted(); ++i) {
      auto cmd = core.step(0.02, fb);
      assert(cmd.valid);
      for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
        if (j != KNEE_RIGHT) fb.joints_rad[j] = cmd.target_rad[j];
      }
    }
    assert(core.faulted());
  }
  {
    ControlCore core;
    auto fb = valid_feedback();
    reach_retract(core, fb);
    fb.caster_left_on_step = false;
    assert(core.step(0.02, fb).valid && core.faulted());
  }
  {
    ControlCore core;
    auto fb = valid_feedback();
    reach_advance(core, fb);
    assert(core.step(0.02, fb).valid && core.faulted());
  }
  {
    ControlCore core;
    auto fb = valid_feedback();
    reach_advance(core, fb);
    fb.knee_motor_clearance_valid = true;
    fb.knee_motor_clearance_m = 0.02;
    assert(core.step(0.02, fb).valid && core.climb_phase() == ClimbPhase::LIFT_LEGS);
    fb.supports_valid = false;
    assert(core.step(0.02, fb).valid && core.faulted());
  }
  {
    ControlCore core;
    auto fb = valid_feedback();
    Behavior behavior;
    assert(!parse_behavior("avoid_obstacle", behavior));
    assert(!core.set_behavior(Behavior::AVOID_OBSTACLE));
    assert(!core.set_joint_speed(nan));
    assert(!core.set_joint_speed(31.0));
    assert(core.set_joint_speed(13.0));
    assert(core.set_behavior(Behavior::WALK));
    for (int i = 0; i < 600; ++i) {
      auto cmd = core.step(0.02, fb);
      assert(cmd.valid && !core.faulted());
      for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
        assert(std::abs(cmd.target_rad[j] - fb.joints_rad[j]) <= 13 * DEG * 0.02 + 1e-12);
      }
      fb.joints_rad = cmd.target_rad;
    }
  }
  std::cout << "OK: NaN, rearme, reloj, bloqueo individual, apoyos, proximidad y velocidad.\n";
}
