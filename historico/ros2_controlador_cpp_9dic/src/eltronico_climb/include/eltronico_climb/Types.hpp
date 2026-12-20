#ifndef ELTRONICO_CLIMB__TYPES_HPP_
#define ELTRONICO_CLIMB__TYPES_HPP_

// Control cinemático sin dependencias de ROS. Ángulos en radianes.
// Ordenes manuales independientes; contactos y geometria solo diagnostico.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace eltronico_climb
{

constexpr double PI = 3.14159265358979323846;
constexpr double DEG = PI / 180.0;

enum class Behavior { IDLE, RETRACT_FRONT, EXTEND_FRONT, ADVANCE, LIFT_LEGS, MOVIMIENTO_EFICIENTE };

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
    case Behavior::RETRACT_FRONT: return "RETRACT_FRONT";
    case Behavior::EXTEND_FRONT: return "EXTEND_FRONT";
    case Behavior::ADVANCE: return "ADVANCE";
    case Behavior::LIFT_LEGS: return "LIFT_LEGS";
    case Behavior::MOVIMIENTO_EFICIENTE: return "MOVIMIENTO_EFICIENTE";
  }
  return "UNKNOWN";
}
inline bool parse_behavior(const std::string & str, Behavior & result)
{
  if (str == "idle") result = Behavior::IDLE;
  else if (str == "retract_front") result = Behavior::RETRACT_FRONT;
  else if (str == "extend_front") result = Behavior::EXTEND_FRONT;
  else if (str == "advance") result = Behavior::ADVANCE;
  else if (str == "lift_legs") result = Behavior::LIFT_LEGS;
  else if (str == "movimiento_eficiente") result = Behavior::MOVIMIENTO_EFICIENTE;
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
  double edge_clearance_m = 1e6;  // Distancia del centro de la rueda más retrasada al borde.
  double caster_left_gap_m = 1e6;  // Altura de la parte inferior de la rueda sobre la huella.
  double caster_right_gap_m = 1e6;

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

}  // namespace eltronico_climb

#endif  // ELTRONICO_CLIMB__TYPES_HPP_
