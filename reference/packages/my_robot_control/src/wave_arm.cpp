#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <chrono>
#include <thread>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("wave_arm_node");

  moveit::planning_interface::MoveGroupInterface move_group(node, "right_arm");

  // 获取当前关节状态
  auto current_state = move_group.getCurrentState();
  if (!current_state) {
    RCLCPP_ERROR(node->get_logger(), "❌ Failed to get current robot state!");
    rclcpp::shutdown();
    return -1;
  }

  // 获取当前关节位置
  std::vector<double> current_joint_values;
  current_state->copyJointGroupPositions(
    move_group.getCurrentState()->getJointModelGroup("right_arm"), 
    current_joint_values
  );

  RCLCPP_INFO(node->get_logger(), "🤖 Starting wave motion...");

  // ============================================
  // 第一步：抬起手臂到挥手位置
  // ============================================
  // 基于URDF中定义的关节限制，设置一个安全的挥手姿态
  // 关节顺序: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_yaw, wrist_roll]
  std::vector<double> wave_pose = {
    0.0,        // right_shoulder_pan: 保持中立
    -1.2,       // right_shoulder_lift: 抬起手臂 (范围: -3.48 ~ 0.009)
    0.8,        // right_elbow_flex: 肘部弯曲 (范围: -0.012 ~ 3.33)
    -0.5,       // right_wrist_flex: 腕部下弯 (范围: -1.67 ~ 1.58)
    0.0,        // right_wrist_yaw: 保持中立 (范围: -1.48 ~ 1.48)
    0.0         // right_wrist_roll: 保持中立 (范围: -3.14 ~ 3.14)
  };

  // 打印目标关节值
  std::vector<std::string> joint_names = move_group.getJointNames();
  RCLCPP_INFO(node->get_logger(), "📊 Target joint values:");
  for (size_t i = 0; i < wave_pose.size() && i < joint_names.size(); i++) {
    RCLCPP_INFO(node->get_logger(), "  %s: %.3f rad (%.1f°)", 
                joint_names[i].c_str(), wave_pose[i], wave_pose[i] * 180.0 / 3.14159);
  }

  move_group.setJointValueTarget(wave_pose);
  
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  
  if (!success) {
    RCLCPP_ERROR(node->get_logger(), "❌ Failed to plan lift motion!");
    RCLCPP_INFO(node->get_logger(), "💡 Try adjusting the joint angles in the code.");
    rclcpp::shutdown();
    return -1;
  }

  RCLCPP_INFO(node->get_logger(), "⬆️ Lifting arm to wave position...");
  move_group.execute(plan);
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  // ============================================
  // 第二步：挥手（摆动腕部偏航关节）
  // ============================================
  RCLCPP_INFO(node->get_logger(), "👋 Waving...");

  int num_waves = 4;
  
  for (int i = 0; i < num_waves; i++) {
    // 向左摆动（腕部偏航左转）
    std::vector<double> left_wave = wave_pose;
    left_wave[4] = -0.8;  // right_wrist_yaw: 向左 (范围: -1.48 ~ 1.48)
    
    move_group.setJointValueTarget(left_wave);
    success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (success) {
      move_group.execute(plan);
      RCLCPP_INFO(node->get_logger(), "👈 Left %d", i+1);
    } else {
      RCLCPP_WARN(node->get_logger(), "⚠️ Left plan failed");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    // 向右摆动（腕部偏航右转）
    std::vector<double> right_wave = wave_pose;
    right_wave[4] = 0.8;   // right_wrist_yaw: 向右 (范围: -1.48 ~ 1.48)
    
    move_group.setJointValueTarget(right_wave);
    success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (success) {
      move_group.execute(plan);
      RCLCPP_INFO(node->get_logger(), "👉 Right %d", i+1);
    } else {
      RCLCPP_WARN(node->get_logger(), "⚠️ Right plan failed");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
  }

  // ============================================
  // 第三步：回到初始位置
  // ============================================
  RCLCPP_INFO(node->get_logger(), "⬇️ Returning to initial position...");
  move_group.setJointValueTarget(current_joint_values);
  success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  if (success) {
    move_group.execute(plan);
  }

  RCLCPP_INFO(node->get_logger(), "✅ Wave complete!");
  rclcpp::shutdown();
  return 0;
}
