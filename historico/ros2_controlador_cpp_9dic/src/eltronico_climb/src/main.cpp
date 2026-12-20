#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "eltronico_climb/ClimbController.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<eltronico_climb::ClimbController>();
  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}
