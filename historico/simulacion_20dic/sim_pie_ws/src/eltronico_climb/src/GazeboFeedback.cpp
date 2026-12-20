#include "eltronico_climb/GazeboFeedback.hpp"

namespace eltronico_climb::gazebo_feedback
{

// Rotación de un vector desde el sistema base al sistema mundo.
std::array<double, 3> rotate(
  const std::array<double, 4> & q, const std::array<double, 3> & v)
{
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const double tx = 2.0 * (y * v[2] - z * v[1]);
  const double ty = 2.0 * (z * v[0] - x * v[2]);
  const double tz = 2.0 * (x * v[1] - y * v[0]);
  return {{
    v[0] + w * tx + y * tz - z * ty,
    v[1] + w * ty + z * tx - x * tz,
    v[2] + w * tz + x * ty - y * tx
  }};
}

// Extrae orientación tridimensional; la odometría es ground truth de Gazebo,
// no una IMU física ni una estimación mediante filtro complementario.
std::array<double, 3> to_rpy(const std::array<double, 4> & q)
{
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const double roll = std::atan2(2.0 * (w*x + y*z), 1.0 - 2.0 * (x*x + y*y));
  const double pitch_sin = 2.0 * (w*y - z*x);
  const double pitch = std::asin(clamp(pitch_sin, -1.0, 1.0));
  const double yaw = std::atan2(2.0 * (w*z + x*y), 1.0 - 2.0 * (y*y + z*z));
  return {{roll, pitch, yaw}};
}

bool is_stair_contact(const ros_gz_interfaces::msg::Contacts & msg, double top_z)
{
  for (const auto & contact : msg.contacts) {
    const bool stair = contact.collision1.name.find("escaleras") != std::string::npos ||
                       contact.collision2.name.find("escaleras") != std::string::npos;
    if (!stair) continue;
    // Exigir un contacto cerca de la cara superior, no con la contrahuella.
    for (std::size_t i = 0; i < contact.positions.size(); ++i) {
      const double z = contact.positions[i].z;
      const bool vertical = i < contact.normals.size() &&
        std::abs(contact.normals[i].z) > 0.90;
      if (vertical && z >= top_z - 0.004 && z <= top_z + 0.012) {
        return true;
      }
    }
  }
  return false;
}

void update_geometry(
  Feedback & feedback, const std::array<double, 4> & quaternion_xyzw,
  int step_number, double stair_origin_x, bool geometric_clearance)
{
  const double edge = stair_origin_x + STEP_EDGES[step_number-1];
  const double top = STEP_TOPS[step_number-1];
  const auto left = rotate(quaternion_xyzw, {{0.112, -0.027, 0.19325}});
  const auto right = rotate(quaternion_xyzw, {{0.112, 0.027, 0.19325}});
  const double left_x = feedback.x_m + left[0];
  const double right_x = feedback.x_m + right[0];
  const double left_z = feedback.z_m + left[2];
  const double right_z = feedback.z_m + right[2];
  feedback.both_casters_above_step =
    left_x >= edge + 0.001 && right_x >= edge + 0.001 &&
    left_z >= top + CASTER_RADIUS * 0.5 &&
    right_z >= top + CASTER_RADIUS * 0.5;
  feedback.edge_clearance_m = edge - std::min(left_x, right_x);
  feedback.caster_left_gap_m = left_z - CASTER_RADIUS - top;
  feedback.caster_right_gap_m = right_z - CASTER_RADIUS - top;

  // Esta es una aproximación geométrica del motor de rodilla. NO incluye
  // contactos, mallas ni el cálculo de distancia real de PyBullet.
  // Solo se usa cuando el operador la habilita para ensayos de simulación.
  feedback.knee_motor_clearance_valid = geometric_clearance;
  if (geometric_clearance) {
    double nearest_x = -1e9;
    for (const auto hip : {HIP_LEFT, HIP_RIGHT}) {
      const double angle = feedback.joints_rad[hip];
      // Centro aproximado de la caja del motor expresado en la base.
      const double motor_x = -0.005 + 0.0335 * std::cos(angle) + 0.072365 * std::sin(angle);
      const double motor_z = 0.214 + 0.0335 * std::sin(angle) - 0.072365 * std::cos(angle);
      const auto v = rotate(quaternion_xyzw, {{motor_x, 0.0, motor_z}});
      nearest_x = std::max(nearest_x, feedback.x_m + v[0]);
    }
    feedback.knee_motor_clearance_m = edge - nearest_x;
  }
}

}  // namespace eltronico_climb::gazebo_feedback
