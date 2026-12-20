#include "eltronico/ControlCore.hpp"
#include "eltronico/GearTransmission.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

int main()
{
  using namespace eltronico;
  ControlCore core;
  Feedback fb;
  fb.joints_valid = fb.imu_valid = fb.pose_valid = true;
  fb.joints_rad[FRONT_PITCH] = 4.0 * DEG;
  assert(core.set_behavior(Behavior::TURN_LEFT));
  std::vector<JointArray> cmds;
  constexpr double dt = 0.02;
  for (int i = 0; i < 600; ++i) {
    // La correccion de rumbo no debe cancelar el movimiento de una pata.
    fb.yaw_rad = 0.2 * std::sin(i * dt);
    fb.yaw_rate_rad_s = 0.2 * std::cos(i * dt);
    const auto cmd = core.step(dt, fb);
    assert(cmd.valid && !core.faulted());
    const auto a = actuator_targets(cmd.target_rad);
    for (std::size_t j = 0; j < FRONT_PITCH; ++j) {
      assert(std::abs(a[JOINT_COUNT+j]-3.0*a[j]) < 1e-12);
      assert(std::abs(cmd.target_rad[j]-fb.joints_rad[j]) <= 30.0*DEG*dt+1e-12);
    }
    fb.joints_rad = cmd.target_rad;
    cmds.push_back(cmd.target_rad);
  }
  double min_hip = 1e9, max_hip = -1e9, max_knee = 0;
  for (std::size_t i = 200; i < 525; ++i) {
    const auto & a = cmds[i];
    const auto & b = cmds[i+75]; // Medio periodo de tres segundos.
    assert(std::abs(a[HIP_LEFT]-b[HIP_RIGHT]) < 1e-9);
    assert(std::abs(a[KNEE_LEFT]-b[KNEE_RIGHT]) < 1e-9);
    assert(std::abs(a[FRONT_PITCH]) < 1e-12);
    min_hip = std::min(min_hip, a[HIP_LEFT]);
    max_hip = std::max(max_hip, a[HIP_LEFT]);
    max_knee = std::max(max_knee, a[KNEE_LEFT]);
  }
  assert((max_hip-min_hip)/DEG > 19.0);
  assert(max_knee/DEG > 9.5);
  std::cout << "OK: simetria a 1.5 s, cadera " << min_hip/DEG << ".." << max_hip/DEG
            << " grados, rodilla 0.." << max_knee/DEG << " grados.\n";
}
