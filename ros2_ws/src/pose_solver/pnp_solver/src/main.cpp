#include "pnp_solver/pnp_solver_node.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    rclcpp::spin(std::make_shared<pnp_solver::PnpSolverNode>());
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("pnp_solver"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
