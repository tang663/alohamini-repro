#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <chrono>
#include <thread>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("test_single_joint");

  moveit::planning_interface::MoveGroupInterface move_group(node, "right_arm");

  // 获取当前状态
  auto current_state = move_group.getCurrentState();
  if (!current_state) {
    RCLCPP_ERROR(node->get_logger(), "❌ Failed to get current state!");
    rclcpp::shutdown();
    return -1;
  }

  std::vector<double> current_joint_values;
  current_state->copyJointGroupPositions(
    move_group.getCurrentState()->getJointModelGroup("right_arm"), 
    current_joint_values
  );

  // 打印当前关节值
  auto joint_names = move_group.getJointNames();
  RCLCPP_INFO(node->get_logger(), "📊 Current joint values:");
  for (size_t i = 0; i < current_joint_values.size() && i < joint_names.size(); i++) {
    RCLCPP_INFO(node->get_logger(), "  %s = %.3f rad (%.1f°)", 
                joint_names[i].c_str(), current_joint_values[i], 
                current_joint_values[i] * 180.0 / 3.14159);
  }

  // ============================================
  // 测试1：只动肘部关节（最简单）
  // ============================================
  RCLCPP_INFO(node->get_logger(), "🔧 Test 1: Move elbow only");
  
  std::vector<double> test_pose = current_joint_values;
  // 只修改肘部关节（索引2）
  test_pose[2] = 0.5;  // right_elbow_flex = 0.5 rad (约29°)

  move_group.setJointValueTarget(test_pose);
  
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  
  if (success) {
    RCLCPP_INFO(node->get_logger(), "✅ Elbow plan successful!");
    move_group.execute(plan);
  } else {
    RCLCPP_ERROR(node->get_logger(), "❌ Elbow plan failed!");
  }

  std::this_thread::sleep_for(std::chrono::seconds(2));

  // ============================================
  // 测试2：只动肩部抬升关节
  // ============================================
  RCLCPP_INFO(node->get_logger(), "🔧 Test 2: Move shoulder lift only");
  
  std::vector<double> test_pose2 = current_joint_values;
  test_pose2[1] = -0.5;  // right_shoulder_lift = -0.5 rad

  move_group.setJointValueTarget(test_pose2);
  success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  
  if (success) {
    RCLCPP_INFO(node->get_logger(), "✅ Shoulder plan successful!");
    move_group.execute(plan);
  } else {
    RCLCPP_ERROR(node->get_logger(), "❌ Shoulder plan failed!");
  }

  rclcpp::shutdown();
  return 0;
}
