#ifndef ELTRONICO__CONTROL_CORE_HPP_
#define ELTRONICO__CONTROL_CORE_HPP_

#include <vector>
#include "eltronico/Types.hpp"

namespace eltronico
{

class ControlCore
{
public:
  Behavior behavior() const {return behavior_;}
  ClimbPhase climb_phase() const {return climb_phase_;}
  bool faulted() const {return faulted_;}
  // true mientras vuelve a la postura inicial tras cambiar de behaviour.
  bool returning_to_initial_pose() const {return returning_to_initial_pose_;}

  // Solo diagnóstico en Gazebo: marcha sin realimentación de orientación.
  // No habilitar en el hardware físico.
  void set_walk_open_loop_test(bool enabled) {walk_open_loop_test_ = enabled;}
  const std::string & fault_reason() const {return fault_reason_;}

  // Ajuste exclusivo de WALK en suelo llano. No reinicia la fase de marcha.
  static constexpr double MIN_WALK_PERIOD_S = 2.0;
  static constexpr double MAX_WALK_PERIOD_S = 6.0;
  bool set_walk_period(double seconds);
  double walk_period() const {return walk_period_s_;}

  // Amplitudes articulares nominales en llano, antes del corrector de rumbo.
  // Son rangos de ensayo en simulación, no límites mecánicos certificados.
  static constexpr double DEFAULT_WALK_HIP_AMP_DEG = 7.2;
  static constexpr double DEFAULT_WALK_KNEE_AMP_DEG = 9.6;
  static constexpr double MIN_WALK_HIP_AMP_DEG = 5.0;
  static constexpr double MAX_WALK_HIP_AMP_DEG = 12.0;
  static constexpr double MIN_WALK_KNEE_AMP_DEG = 6.0;
  static constexpr double MAX_WALK_KNEE_AMP_DEG = 15.0;
  bool set_walk_amplitudes(double hip_deg, double knee_deg);
  double walk_hip_amp() const {return walk_hip_amp_deg_;}
  double walk_knee_amp() const {return walk_knee_amp_deg_;}

  bool set_behavior(Behavior next);

  // Interruption after motion starts latches a fault; no automatic restart.
  Command interrupt(const std::string & reason, const Feedback & fb);

  bool set_joint_speed(double degrees_per_second);

  Command step(double dt, const Feedback & fb);

private:
  static bool finite_joints(const JointArray & joints);

  static bool supports_confirmed(const Feedback & fb);

  static bool finite_pose(const Feedback & fb);

  void reset_motion();

  Command hold(const Feedback & fb, const std::string & detail);

  Command fail(const std::string & reason, const Feedback & fb);

  void begin_motion(const Feedback & fb);

  JointArray gait_targets(double cycles, double left_scale, double right_scale,
                          bool paired, double amplitude, double hip_factor = 1.0,
                          double knee_factor = 1.0) const;

  Command move_toward(double dt, const Feedback & fb, JointArray desired,
                      double speed_rad_s, const std::string & label);

  Command make_gait(double dt, const Feedback & fb, bool folded);

  bool check_joint_motion(double dt, const Feedback & fb);

  Command step_walk(double dt, const Feedback & fb);

  void change_phase(ClimbPhase next);

  void create_lift_waypoints(const Feedback & fb);

  Command step_climb(double dt, const Feedback & fb);

  Behavior behavior_ = Behavior::IDLE;
  ClimbPhase climb_phase_ = ClimbPhase::APPROACH_STEP;
  bool initialized_ = false;
  bool climb_initialized_ = false;
  bool returning_to_initial_pose_ = false;
  bool initial_pose_captured_ = false;
  bool faulted_ = false;
  bool hold_captured_ = false;
  bool walk_folded_ = false;
  bool walk_open_loop_test_ = false;
  std::string fault_reason_;
  JointArray held_joints_{};
  JointArray previous_command_{};
  JointArray initial_pose_{};
  JointArray walk_start_joints_{};
  std::vector<JointArray> waypoints_;
  std::size_t waypoint_index_ = 0;
  double heading_reference_ = 0.0;
  double roll_reference_ = 0.0;
  double pitch_reference_ = 0.0;
  double gait_cycles_ = 0.0;
  double elapsed_s_ = 0.0;
  double phase_elapsed_s_ = 0.0;
  double dwell_s_ = 0.0;
  double waypoint_elapsed_s_ = 0.0;
  double climb_start_height_m_ = 0.0;
  double watchdog_elapsed_s_ = 0.0;
  JointArray watchdog_measured_start_{};
  JointArray watchdog_requested_start_{};
  JointArray watchdog_measured_max_{};
  JointArray watchdog_requested_max_{};
  JointArray last_finite_joints_{};
  bool have_finite_joints_ = false;

  static constexpr double STANCE = 0.62;
  static constexpr double GAIT_PHASE = 0.92;
  static constexpr double GAIT_PERIOD_S = 3.0;
  double walk_period_s_ = GAIT_PERIOD_S;
  double walk_hip_amp_deg_ = DEFAULT_WALK_HIP_AMP_DEG;
  double walk_knee_amp_deg_ = DEFAULT_WALK_KNEE_AMP_DEG;
  double active_hip_amp_deg_ = DEFAULT_WALK_HIP_AMP_DEG;
  double active_knee_amp_deg_ = DEFAULT_WALK_KNEE_AMP_DEG;
  static constexpr double STAIR_GAIT_PERIOD_S = 6.0;
  static constexpr double BRAKE_DISTANCE_M = 0.06;
  static constexpr double WALK_BRAKE_DISTANCE_M = 0.03;  // Aproximación corta en simulación.
  static constexpr double MOTOR_TRIGGER_M = 0.030;
  double joint_speed_rad_s_ = 30.0 * DEG;
  static constexpr double YAW_KP = 5.0;
  static constexpr double YAW_KD = 0.5;
  static constexpr double MAX_STEER = 0.35;
};

}  // namespace eltronico

#endif  // ELTRONICO__CONTROL_CORE_HPP_
