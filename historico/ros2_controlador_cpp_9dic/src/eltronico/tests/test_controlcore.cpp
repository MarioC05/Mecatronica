// Pruebas sin ROS: transiciones cinemáticas, fallos y precondiciones de subida.
// Compilar: g++ -std=c++17 -Iinclude tests/test_controlcore.cpp -o /tmp/test_eltronico
#include "eltronico/ControlCore.hpp"
#include "eltronico/GearTransmission.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

int main()
{
  using namespace eltronico;
  constexpr double dt = 0.02;
  // Ángulos diferentes a ambos lados para detectar cruces de índices/signos.
  const JointArray q{{0.1, -0.2, -0.3, 0.4, 0.5}};
  const auto a = actuator_targets(q);
  for (std::size_t i = 0; i < JOINT_COUNT; ++i) assert(a[i] == q[i]);
  for (std::size_t i = 0; i < FRONT_PITCH; ++i) {
    assert(std::abs(a[JOINT_COUNT + i] - 3.0 * q[i]) < 1e-12);
  }
  // Una vuelta de salida debe conservar tres vueltas de motor, sin wrap.
  const auto turns = actuator_targets(JointArray{{2 * PI, -2 * PI, PI, -PI, 0}});
  assert(std::abs(turns[5] - 6 * PI) < 1e-12);
  assert(std::abs(turns[6] + 6 * PI) < 1e-12);
  ControlCore core;
  Feedback fb;
  fb.joints_valid = true;
  assert(core.set_behavior(Behavior::WALK));
  auto cmd = core.step(dt, fb);
  assert(!cmd.valid);  // Sin odometría no arrancamos inadvertidamente.

  core.set_walk_open_loop_test(true);
  std::array<bool, FRONT_PITCH> hubo_marcha{};
  for (int i = 0; i < 200; ++i) {
    cmd = core.step(dt, fb);
    assert(cmd.valid);
    const auto motors = actuator_targets(cmd.target_rad);
    for (std::size_t j = 0; j < FRONT_PITCH; ++j) {
      hubo_marcha[j] |= std::abs(cmd.target_rad[j]) > 1e-4;
      assert(std::abs(motors[JOINT_COUNT + j] - 3.0 * cmd.target_rad[j]) < 1e-12);
    }
    // Simulamos seguimiento real de los actuadores para la vigilancia de movimiento.
    fb.joints_rad = cmd.target_rad;
  }
  for (bool mueve : hubo_marcha) assert(mueve);

  core.set_walk_open_loop_test(false);
  assert(core.set_behavior(Behavior::IDLE));
  assert(core.set_behavior(Behavior::CLIMB));
  fb = Feedback{};
  fb.joints_valid = true;
  fb.imu_valid = true;
  fb.pose_valid = true;
  fb.edge_clearance_m = 0.2;
  cmd = core.step(dt, fb);
  assert(cmd.valid);
  assert(core.climb_phase() == ClimbPhase::APPROACH_STEP);

  fb.both_casters_above_step = true;
  for (int i = 0; i < 4; ++i) cmd = core.step(dt, fb);
  assert(core.climb_phase() == ClimbPhase::CHECK_SUPPORT);
  for (int i = 0; i < 15; ++i) cmd = core.step(dt, fb);
  assert(core.climb_phase() == ClimbPhase::CHECK_SUPPORT);  // Sin apoyo real no pasa.

  fb.supports_valid = true;
  fb.caster_left_on_step = true;
  fb.caster_right_on_step = true;
  for (int i = 0; i < 10; ++i) cmd = core.step(dt, fb);
  assert(core.climb_phase() == ClimbPhase::RETRACT_FRONT);
  cmd = core.step(dt, fb);
  assert(cmd.valid);
  // La medida debe estar disponible antes del primer tick de ADVANCE.
  fb.knee_motor_clearance_valid = true;
  fb.knee_motor_clearance_m = 0.2;
  fb.joints_rad[FRONT_PITCH] = PI / 2.0;
  for (int i = 0; i < 12; ++i) cmd = core.step(dt, fb);
  assert(core.climb_phase() == ClimbPhase::ADVANCE);

  fb.knee_motor_clearance_valid = true;
  fb.knee_motor_clearance_m = 0.02;
  cmd = core.step(dt, fb);
  assert(core.climb_phase() == ClimbPhase::LIFT_LEGS);

  for (int deg = 10; deg <= 90; deg += 10) {
    fb.joints_rad[HIP_LEFT] = fb.joints_rad[HIP_RIGHT] = -deg * DEG;
    fb.joints_rad[KNEE_LEFT] = fb.joints_rad[KNEE_RIGHT] =
      std::min(135.0, 1.5 * deg) * DEG;
    for (int i = 0; i < 12; ++i) cmd = core.step(dt, fb);
  }
  for (double deg : {150.0, 165.0, 180.0}) {
    fb.joints_rad[HIP_LEFT] = fb.joints_rad[HIP_RIGHT] = -90.0 * DEG;
    fb.joints_rad[KNEE_LEFT] = fb.joints_rad[KNEE_RIGHT] = deg * DEG;
    for (int i = 0; i < 12; ++i) cmd = core.step(dt, fb);
  }
  assert(core.climb_phase() == ClimbPhase::VERIFY_SUPPORT);
  fb.z_m = 0.1;
  for (int i = 0; i < 17; ++i) cmd = core.step(dt, fb);
  assert(core.climb_phase() == ClimbPhase::COMPLETE);
  std::cout << "OK: WALK y las siete fases de CLIMB con feedback simulado.\n";
}
