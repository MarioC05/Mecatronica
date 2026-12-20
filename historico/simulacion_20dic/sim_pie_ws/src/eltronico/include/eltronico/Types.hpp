#ifndef ELTRONICO__TYPES_HPP_
#define ELTRONICO__TYPES_HPP_

// Control cinemático sin dependencias de ROS. Ángulos en radianes.
// La subida usa el orden del Python original, pero exige estados medidos
// y validaciones de apoyo: ningún temporizador sustituye a un sensor.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace eltronico
{

constexpr double PI = 3.14159265358979323846;
constexpr double DEG = PI / 180.0;

enum class Behavior { IDLE, WALK, AVOID_OBSTACLE, CLIMB, TURN_LEFT, TURN_RIGHT };

inline bool is_walk_behavior(Behavior value)
{
  return value == Behavior::WALK || value == Behavior::TURN_LEFT ||
         value == Behavior::TURN_RIGHT;
}
enum class ClimbPhase {
  APPROACH_STEP, CHECK_SUPPORT, RETRACT_FRONT, ADVANCE,
  LIFT_LEGS, VERIFY_SUPPORT, COMPLETE
};

enum JointIndex : std::size_t {
  HIP_LEFT = 0, KNEE_LEFT = 1, HIP_RIGHT = 2, KNEE_RIGHT = 3,
  FRONT_PITCH = 4, JOINT_COUNT = 5
};
using JointArray = std::array<double, JOINT_COUNT>;

inline double clamp(double x, double min, double max)
{
  return std::max(min, std::min(x, max));
}
inline double wrap(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}
inline const char * to_string(Behavior value)
{
  switch (value) {
    case Behavior::IDLE: return "IDLE";
    case Behavior::WALK: return "WALK";
    case Behavior::TURN_LEFT: return "TURN_LEFT";
    case Behavior::TURN_RIGHT: return "TURN_RIGHT";
    case Behavior::AVOID_OBSTACLE: return "AVOID_OBSTACLE";
    case Behavior::CLIMB: return "CLIMB";
  }
  return "UNKNOWN";
}
inline const char * to_string(ClimbPhase value)
{
  switch (value) {
    case ClimbPhase::APPROACH_STEP: return "APPROACH_STEP";
    case ClimbPhase::CHECK_SUPPORT: return "CHECK_SUPPORT";
    case ClimbPhase::RETRACT_FRONT: return "RETRACT_FRONT";
    case ClimbPhase::ADVANCE: return "ADVANCE";
    case ClimbPhase::LIFT_LEGS: return "LIFT_LEGS";
    case ClimbPhase::VERIFY_SUPPORT: return "VERIFY_SUPPORT";
    case ClimbPhase::COMPLETE: return "COMPLETE";
  }
  return "UNKNOWN";
}
inline bool parse_behavior(const std::string & str, Behavior & result)
{
  if (str == "idle" || str == "IDLE") result = Behavior::IDLE;
  else if (str == "walk" || str == "WALK") result = Behavior::WALK;
  else if (str == "turn_left" || str == "TURN_LEFT") result = Behavior::TURN_LEFT;
  else if (str == "turn_right" || str == "TURN_RIGHT") result = Behavior::TURN_RIGHT;
  else if (str == "climb" || str == "CLIMB") result = Behavior::CLIMB;
  else return false;
  return true;
}

struct Feedback
{
  bool joints_valid = false;
  bool imu_valid = false;  // En Gazebo se utiliza la orientación de odometría 3D.
  bool pose_valid = false;
  JointArray joints_rad{};
  double roll_rad = 0.0;
  double pitch_rad = 0.0;
  double yaw_rad = 0.0;
  double yaw_rate_rad_s = 0.0;
  double x_m = 0.0;
  double z_m = 0.0;

  // Datos de la escalera. Contactos de Gazebo, NO estimaciones por tiempo.
  bool supports_valid = false;
  bool caster_left_on_step = false;
  bool caster_right_on_step = false;
  bool both_casters_above_step = false;
  double edge_clearance_m = 1e6;  // Proyección del centro de ruedas a la contrahuella.

  // Proximidad: se activa solo con un medidor válido (o con aproximación
  // geométrica habilitada explícitamente en el nodo de simulación).
  bool knee_motor_clearance_valid = false;
  double knee_motor_clearance_m = 1e6;
};

struct Command
{
  bool valid = false;
  JointArray target_rad{};
  std::string detail;
};

}  // namespace eltronico

#endif  // ELTRONICO__TYPES_HPP_
