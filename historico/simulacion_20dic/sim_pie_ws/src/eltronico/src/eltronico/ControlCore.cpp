#include "eltronico/ControlCore.hpp"

namespace eltronico
{

bool ControlCore::set_walk_period(double seconds)
{
  if (!std::isfinite(seconds) || seconds < MIN_WALK_PERIOD_S ||
      seconds > MAX_WALK_PERIOD_S) return false;
  walk_period_s_ = seconds;
  return true;
}

bool ControlCore::set_walk_amplitudes(double hip_deg, double knee_deg)
{
  if (!std::isfinite(hip_deg) || !std::isfinite(knee_deg) ||
      hip_deg < MIN_WALK_HIP_AMP_DEG || hip_deg > MAX_WALK_HIP_AMP_DEG ||
      knee_deg < MIN_WALK_KNEE_AMP_DEG || knee_deg > MAX_WALK_KNEE_AMP_DEG) return false;
  walk_hip_amp_deg_ = hip_deg;
  walk_knee_amp_deg_ = knee_deg;
  return true;
}

bool ControlCore::set_behavior(Behavior next)
{
  if (next == Behavior::AVOID_OBSTACLE) return false;
  if (faulted_ && next != Behavior::IDLE) return false;
  if (next == behavior_ && !faulted_) return true;
  if (next == Behavior::IDLE && faulted_) {
    faulted_ = false;
    fault_reason_.clear();
  }
  behavior_ = next;
  reset_motion();
  climb_phase_ = ClimbPhase::APPROACH_STEP;
  returning_to_initial_pose_ = true;
  return true;
}

Command ControlCore::interrupt(const std::string & reason, const Feedback & fb)
{
  if (behavior_ != Behavior::IDLE && (initialized_ || climb_initialized_)) {
    return fail(reason, fb);
  }
  return Command{false, {}, reason};
}

bool ControlCore::set_joint_speed(double degrees_per_second)
{
  if (!std::isfinite(degrees_per_second) || degrees_per_second <= 0.0 ||
      degrees_per_second > 30.0) return false;
  joint_speed_rad_s_ = degrees_per_second * DEG;
  return true;
}

Command ControlCore::step(double dt, const Feedback & fb)
{
  Command cmd;
  if (dt <= 0 || !std::isfinite(dt) || dt > 0.2) {
    return interrupt("dt no válido", fb);
  }
  if (behavior_ == Behavior::AVOID_OBSTACLE) {
    cmd.detail = "AVOID_OBSTACLE reservado para navegación";
    return cmd;
  }
  if (!fb.joints_valid) {
    return interrupt("Esperando /joint_states válido", fb);
  }
  for (double q : fb.joints_rad) {
    if (!std::isfinite(q)) return fail("Estado articular no finito", fb);
  }
  last_finite_joints_ = fb.joints_rad;
  have_finite_joints_ = true;
  if (!initial_pose_captured_) {
    initial_pose_ = fb.joints_rad;
    initial_pose_captured_ = true;
  }
  if (returning_to_initial_pose_) {
    bool at_initial_pose = true;
    for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
      at_initial_pose = at_initial_pose &&
        std::abs(wrap(fb.joints_rad[i] - initial_pose_[i])) <= DEG;
    }
    if (!at_initial_pose) {
      return move_toward(dt, fb, initial_pose_, joint_speed_rad_s_,
                         "Regresando a la postura articular inicial");
    }
    // Postura recuperada: continuar en este ciclo, con sus comprobaciones normales.
    returning_to_initial_pose_ = false;
    reset_motion();
  }
  if (behavior_ == Behavior::IDLE) return hold(fb, "IDLE: conservar postura");
  if (!fb.imu_valid || !fb.pose_valid || !finite_pose(fb)) {
    if (is_walk_behavior(behavior_) && walk_open_loop_test_) {
      // Modo diagnóstico: usar postura neutra y desactivar el control de rumbo.
      // CLIMB continúa exigiendo odometría y apoyos medidos.
      Feedback test_fb = fb;
      test_fb.roll_rad = 0.0;
      test_fb.pitch_rad = 0.0;
      test_fb.yaw_rad = 0.0;
      test_fb.yaw_rate_rad_s = 0.0;
      test_fb.edge_clearance_m = 1e6;
      test_fb.x_m = 0.0;
      test_fb.z_m = 0.0;
      return step_walk(dt, test_fb);
    }
    return interrupt("Esperando /eltronico/odom válido (orientación y posición)", fb);
  }
  if (is_walk_behavior(behavior_)) return step_walk(dt, fb);
  return step_climb(dt, fb);
}

bool ControlCore::finite_joints(const JointArray & joints)
{
  return std::all_of(joints.begin(), joints.end(), [](double q) {return std::isfinite(q);});
}

bool ControlCore::supports_confirmed(const Feedback & fb)
{
  return fb.supports_valid && fb.caster_left_on_step && fb.caster_right_on_step;
}

bool ControlCore::finite_pose(const Feedback & fb)
{
  return std::isfinite(fb.roll_rad) && std::isfinite(fb.pitch_rad) &&
         std::isfinite(fb.yaw_rad) && std::isfinite(fb.yaw_rate_rad_s) &&
         std::isfinite(fb.x_m) && std::isfinite(fb.z_m);
}

void ControlCore::reset_motion()
{
  initialized_ = false;
  climb_initialized_ = false;
  gait_cycles_ = 0.0;
  elapsed_s_ = 0.0;
  phase_elapsed_s_ = 0.0;
  dwell_s_ = 0.0;
  waypoint_elapsed_s_ = 0.0;
  waypoint_index_ = 0;
  waypoints_.clear();
  hold_captured_ = false;
  watchdog_elapsed_s_ = 0.0;
}

Command ControlCore::hold(const Feedback & fb, const std::string & detail)
{
  if (!hold_captured_) {
    if (fb.joints_valid && finite_joints(fb.joints_rad)) {
      held_joints_ = fb.joints_rad;
    } else if (have_finite_joints_) {
      held_joints_ = last_finite_joints_;
    } else {
      return Command{false, {}, detail};
    }
    hold_captured_ = true;
  }
  return Command{true, held_joints_, detail};
}

Command ControlCore::fail(const std::string & reason, const Feedback & fb)
{
  faulted_ = true;
  fault_reason_ = reason;
  behavior_ = Behavior::IDLE;
  returning_to_initial_pose_ = false;
  hold_captured_ = false;
  return hold(fb, "FALLO: " + reason);
}

void ControlCore::begin_motion(const Feedback & fb)
{
  initialized_ = true;
  heading_reference_ = fb.yaw_rad;
  roll_reference_ = fb.roll_rad;
  pitch_reference_ = fb.pitch_rad;
  walk_start_joints_ = fb.joints_rad;
  previous_command_ = fb.joints_rad;
  elapsed_s_ = 0.0;
  gait_cycles_ = 0.0;
  hold_captured_ = false;
  watchdog_elapsed_s_ = 0.0;
  walk_folded_ = fb.joints_rad[FRONT_PITCH] >= 80.0 * DEG;
  active_hip_amp_deg_ = walk_hip_amp_deg_;
  active_knee_amp_deg_ = walk_knee_amp_deg_;
}

JointArray ControlCore::gait_targets(double cycles, double left_scale, double right_scale,
  bool paired, double amplitude, double hip_factor,
  double knee_factor) const
{
  JointArray result{};
  const double hip_amp = 12.0 * DEG * amplitude * hip_factor;
  const double knee_amp = 16.0 * DEG * amplitude * knee_factor;
  const double common = 10.0 * DEG * std::min(1.0, (left_scale + right_scale) * 0.5);
  const bool reverse_turn = behavior_ == Behavior::TURN_RIGHT;
  for (int side = 0; side < 2; ++side) {
    const double phase_offset = paired ? 0.0 :
      0.5 * (reverse_turn ? 1 - side : side);
    double phase = std::fmod(cycles + phase_offset + GAIT_PHASE, 1.0);
    if (phase < 0.0) phase += 1.0;
    double hip = 0.0, knee = 0.0;
    if (phase < STANCE) {
      hip = hip_amp * std::cos(PI * phase / STANCE);
    } else {
      const double u = (phase - STANCE) / (1.0 - STANCE);
      hip = -hip_amp * std::cos(PI * u);
      knee = knee_amp * std::sin(PI * u);
    }
    const auto hi = side == 0 ? HIP_LEFT : HIP_RIGHT;
    const auto ki = side == 0 ? KNEE_LEFT : KNEE_RIGHT;
    const double scale = side == 0 ? left_scale : right_scale;
    // En modo de patas emparejadas el Python escala también la rodilla derecha.
    result[hi] = hip * scale - (paired ? common * scale / left_scale : common);
    result[ki] = paired ? knee * scale / left_scale : knee;
  }
  return result;
}

Command ControlCore::move_toward(double dt, const Feedback & fb, JointArray desired,
  double speed_rad_s, const std::string & label)
{
  if (!initialized_) begin_motion(fb);
  Command cmd;
  cmd.valid = true;
  const double max_delta = speed_rad_s * dt;
  for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
    if (i == FRONT_PITCH) desired[i] = clamp(desired[i], 0.0, PI / 2.0);
    const double delta = wrap(desired[i] - previous_command_[i]);
    cmd.target_rad[i] = previous_command_[i] + clamp(delta, -max_delta, max_delta);
    if (i == FRONT_PITCH) cmd.target_rad[i] = clamp(cmd.target_rad[i], 0.0, PI / 2.0);
  }
  previous_command_ = cmd.target_rad;
  cmd.detail = label;
  return cmd;
}

Command ControlCore::make_gait(double dt, const Feedback & fb, bool folded)
{
  if (!initialized_) begin_motion(fb);
  elapsed_s_ += dt;
  const bool adjustable_walk = behavior_ == Behavior::WALK && !folded;
  const double brake_distance = adjustable_walk ? WALK_BRAKE_DISTANCE_M : BRAKE_DISTANCE_M;
  const bool slow = fb.edge_clearance_m < brake_distance && !folded;
  const double period = slow ? STAIR_GAIT_PERIOD_S :
    (adjustable_walk ? walk_period_s_ : GAIT_PERIOD_S);
  gait_cycles_ += dt / period;
  const double error = wrap(fb.yaw_rad - heading_reference_);
  const double steering = clamp(-YAW_KP * error - YAW_KD * fb.yaw_rate_rad_s,
                                -MAX_STEER, MAX_STEER);
  // WALK conserva el corrector de rumbo del antiguo TURN_RIGHT.
  // Los giros conservan el perfil experimental y se diferencian por la fase de patas.
  const bool symmetric_walk = behavior_ == Behavior::TURN_LEFT ||
    behavior_ == Behavior::TURN_RIGHT;
  const double left = symmetric_walk ? 1.0 + MAX_STEER : 1.0 + steering;
  const double right = symmetric_walk ? 1.0 + MAX_STEER : 1.0 - steering;
  // Suavizar cambios en caliente sin resetear la fase ni alterar otros modos.
  const double amplitude_delta = 3.0 * dt;  // grados de amplitud por segundo
  active_hip_amp_deg_ += clamp(walk_hip_amp_deg_ - active_hip_amp_deg_,
                               -amplitude_delta, amplitude_delta);
  active_knee_amp_deg_ += clamp(walk_knee_amp_deg_ - active_knee_amp_deg_,
                                -amplitude_delta, amplitude_delta);
  const bool adjustable_stride = adjustable_walk && !slow;
  JointArray desired = gait_targets(gait_cycles_, left, right, folded,
    folded ? 0.8 : 0.6,
    adjustable_stride ? active_hip_amp_deg_ / DEFAULT_WALK_HIP_AMP_DEG : 1.0,
    adjustable_stride ? active_knee_amp_deg_ / DEFAULT_WALK_KNEE_AMP_DEG : 1.0);
  const double t = clamp(elapsed_s_ / 2.0, 0.0, 1.0);
  const double blend = t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
  for (std::size_t i = 0; i < FRONT_PITCH; ++i) {
    desired[i] = walk_start_joints_[i] + blend * wrap(desired[i] - walk_start_joints_[i]);
  }
  // Conservar la referencia inicial de la palanca en WALK y CLIMB.
  // Los giros conservan su consigna extendida de cero grados.
  desired[FRONT_PITCH] = folded ? PI / 2.0 :
    (symmetric_walk ? 0.0 : walk_start_joints_[FRONT_PITCH]);
  if (!check_joint_motion(dt, fb)) {
    return fail("Articulación sin movimiento: revisar actuador y transmisión", fb);
  }
  return move_toward(dt, fb, desired, joint_speed_rad_s_,
                     folded ? "Marcha emparejada con palanca recogida" :
                     (slow ? "Marcha lenta de aproximación" :
                      (behavior_ == Behavior::TURN_LEFT ? "Giro izquierdo experimental" :
                      (behavior_ == Behavior::TURN_RIGHT ? "Giro derecho experimental" :
                      "Marcha WALK"))));
}

bool ControlCore::check_joint_motion(double dt, const Feedback & fb)
{
  if (watchdog_elapsed_s_ == 0.0) {
    watchdog_measured_start_ = fb.joints_rad;
    watchdog_requested_start_ = previous_command_;
    watchdog_measured_max_.fill(0.0);
    watchdog_requested_max_.fill(0.0);
  }
  for (std::size_t i = 0; i < FRONT_PITCH; ++i) {
    watchdog_measured_max_[i] = std::max(watchdog_measured_max_[i],
      std::abs(wrap(fb.joints_rad[i] - watchdog_measured_start_[i])));
    watchdog_requested_max_[i] = std::max(watchdog_requested_max_[i],
      std::abs(wrap(previous_command_[i] - watchdog_requested_start_[i])));
  }
  watchdog_elapsed_s_ += dt;
  if (watchdog_elapsed_s_ < 6.0) return true;
  watchdog_elapsed_s_ = 0.0;
  for (std::size_t i = 0; i < FRONT_PITCH; ++i) {
    if (watchdog_requested_max_[i] > 3.0 * DEG &&
        watchdog_measured_max_[i] < 1.0 * DEG) return false;
  }
  return true;
}

Command ControlCore::step_walk(double dt, const Feedback & fb)
{
  if (!initialized_) begin_motion(fb);
  const double tilt = std::max(std::abs(wrap(fb.roll_rad - roll_reference_)),
                               std::abs(wrap(fb.pitch_rad - pitch_reference_)));
  if (tilt > 12.0 * DEG) return fail("WALK: inclinación relativa >12 grados", fb);
  return make_gait(dt, fb, walk_folded_);
}

void ControlCore::change_phase(ClimbPhase next)
{
  climb_phase_ = next;
  phase_elapsed_s_ = 0.0;
  dwell_s_ = 0.0;
  hold_captured_ = false;
}

void ControlCore::create_lift_waypoints(const Feedback & fb)
{
  waypoints_.clear();
  const JointArray start = fb.joints_rad;
  for (int hip_deg = 10; hip_deg <= 90; hip_deg += 10) {
    const double knee_deg = std::min(135.0, 1.5 * hip_deg);
    JointArray goal = start;
    goal[HIP_LEFT] -= hip_deg * DEG;
    goal[HIP_RIGHT] -= hip_deg * DEG;
    goal[KNEE_LEFT] += knee_deg * DEG;
    goal[KNEE_RIGHT] += knee_deg * DEG;
    goal[FRONT_PITCH] = PI / 2.0;
    waypoints_.push_back(goal);
  }
  for (double knee_deg : {150.0, 165.0, 180.0}) {
    JointArray goal = start;
    goal[HIP_LEFT] -= 90.0 * DEG;
    goal[HIP_RIGHT] -= 90.0 * DEG;
    goal[KNEE_LEFT] += knee_deg * DEG;
    goal[KNEE_RIGHT] += knee_deg * DEG;
    goal[FRONT_PITCH] = PI / 2.0;
    waypoints_.push_back(goal);
  }
  waypoint_index_ = 0;
  waypoint_elapsed_s_ = 0.0;
  dwell_s_ = 0.0;
  previous_command_ = fb.joints_rad;
  initialized_ = true;
}

Command ControlCore::step_climb(double dt, const Feedback & fb)
{
  if (!climb_initialized_) {
    climb_initialized_ = true;
    climb_start_height_m_ = fb.z_m;
    // El controlador de aproximación se inicializa al primer tick.
  }
  if (std::max(std::abs(fb.roll_rad), std::abs(fb.pitch_rad)) > 10.0 * DEG) {
    return fail("CLIMB: inclinación absoluta >10 grados", fb);
  }
  phase_elapsed_s_ += dt;
  switch (climb_phase_) {
    case ClimbPhase::APPROACH_STEP:
      if (phase_elapsed_s_ > 240.0) return fail("No llega a las ruedas del primer peldaño", fb);
      if (fb.both_casters_above_step) {
        dwell_s_ += dt;
        if (dwell_s_ >= 0.04) {
          change_phase(ClimbPhase::CHECK_SUPPORT);
          return hold(fb, "Ruedas sobre la huella: verificar apoyos");
        }
      } else {
        dwell_s_ = 0.0;
      }
      return make_gait(dt, fb, false);

    case ClimbPhase::CHECK_SUPPORT:
      if (phase_elapsed_s_ > 12.0) return fail("Apoyo de las dos ruedas no confirmado", fb);
      if (supports_confirmed(fb) && fb.both_casters_above_step)
      {
        dwell_s_ += dt;
        if (dwell_s_ >= 0.15) {
          change_phase(ClimbPhase::RETRACT_FRONT);
          initialized_ = false;
          return hold(fb, "Dos apoyos confirmados: iniciar repliegue de la palanca");
        }
      } else {
        dwell_s_ = 0.0;
      }
      return hold(fb, "Esperando contactos reales de ambas ruedas con la huella");

    case ClimbPhase::RETRACT_FRONT: {
      if (!supports_confirmed(fb)) return fail("RETRACT_FRONT: pérdida de apoyos", fb);
      if (phase_elapsed_s_ > 12.0) return fail("Palanca frontal: objetivo 90 grados no alcanzado", fb);
      if (std::abs(fb.joints_rad[FRONT_PITCH] - PI / 2.0) < 8.0 * DEG) {
        dwell_s_ += dt;
        if (dwell_s_ >= 0.20 && fb.caster_left_on_step && fb.caster_right_on_step) {
          change_phase(ClimbPhase::ADVANCE);
          initialized_ = false;
          return hold(fb, "Palanca recogida, iniciar avance con patas emparejadas");
        }
      } else {
        dwell_s_ = 0.0;
      }
      JointArray goal = fb.joints_rad;
      goal[FRONT_PITCH] = PI / 2.0; // Python V4: 90° recogida, 0° extendida.
      if (!initialized_) begin_motion(fb);
      // Congelar las patas mientras se repliega la palanca.
      for (std::size_t i = 0; i < FRONT_PITCH; ++i) goal[i] = walk_start_joints_[i];
      return move_toward(dt, fb, goal, joint_speed_rad_s_, "RETRACT_FRONT: palanca hacia 90 grados");
    }

    case ClimbPhase::ADVANCE:
      if (!supports_confirmed(fb)) return fail("ADVANCE: pérdida de apoyos", fb);
      if (!fb.knee_motor_clearance_valid || !std::isfinite(fb.knee_motor_clearance_m)) {
        return fail("ADVANCE: proximidad al escalón no disponible", fb);
      }
      if (phase_elapsed_s_ > 90.0) return fail("No se ha detectado el motor junto al escalón", fb);
      if (fb.knee_motor_clearance_valid && fb.knee_motor_clearance_m <= MOTOR_TRIGGER_M) {
        if (fb.knee_motor_clearance_m < -0.010) {
          return fail("Motores de rodilla han sobrepasado la contrahuella", fb);
        }
        if (!(fb.supports_valid && fb.caster_left_on_step && fb.caster_right_on_step)) {
          return fail("Plegado bloqueado: falta apoyo de ambas ruedas", fb);
        }
        create_lift_waypoints(fb);
        change_phase(ClimbPhase::LIFT_LEGS);
        return hold(fb, "Riesgo de choque de motores: iniciar plegado bilateral");
      }
      return make_gait(dt, fb, true);

    case ClimbPhase::LIFT_LEGS: {
      if (!supports_confirmed(fb)) return fail("LIFT_LEGS: pérdida de apoyos", fb);
      if (waypoint_index_ >= waypoints_.size()) {
        change_phase(ClimbPhase::VERIFY_SUPPORT);
        return hold(fb, "Articulaciones plegadas; verificar altura y apoyos");
      }
      const auto & goal = waypoints_[waypoint_index_];
      double error = 0.0;
      for (std::size_t i = 0; i < FRONT_PITCH; ++i) {
        error = std::max(error, std::abs(wrap(fb.joints_rad[i] - goal[i])));
      }
      if (error < 5.0 * DEG) {
        dwell_s_ += dt;
        if (dwell_s_ > 0.20) {
          ++waypoint_index_;
          waypoint_elapsed_s_ = 0.0;
          dwell_s_ = 0.0;
          if (waypoint_index_ >= waypoints_.size()) {
            change_phase(ClimbPhase::VERIFY_SUPPORT);
            return hold(fb, "Plegado bilateral completado; verificar apoyo");
          }
        }
      } else {
        dwell_s_ = 0.0;
      }
      waypoint_elapsed_s_ += dt;
      // A 4°/s el recorrido total puede durar más de un minuto.
      if (waypoint_elapsed_s_ > 20.0) {
        return fail("Waypoint de plegado no alcanzado (revisar actuadores y contactos)", fb);
      }
      return move_toward(dt, fb, waypoints_[waypoint_index_], std::min(4.0 * DEG, joint_speed_rad_s_),
                         "LIFT_LEGS: waypoint " + std::to_string(waypoint_index_ + 1) +
                         "/" + std::to_string(waypoints_.size()));
    }

    case ClimbPhase::VERIFY_SUPPORT:
      if (phase_elapsed_s_ > 12.0) return fail("No se ha verificado la subida del torso", fb);
      if (fb.supports_valid && fb.caster_left_on_step && fb.caster_right_on_step &&
          fb.z_m >= climb_start_height_m_ + 0.08)
      {
        dwell_s_ += dt;
        if (dwell_s_ >= 0.30) {
          change_phase(ClimbPhase::COMPLETE);
          return hold(fb, "CLIMB completo: peldaño superado; esperando IDLE");
        }
      } else {
        dwell_s_ = 0.0;
      }
      return hold(fb, "Verificando contactos y altura del torso");

    case ClimbPhase::COMPLETE:
      return hold(fb, "Subida de un peldaño completada; cambiar a IDLE");
  }
  return hold(fb, "Estado de subida desconocido");
}

}  // namespace eltronico
