#ifndef ART7BY_ARM_PLANNING__PLANNING_INTERFACE_NODE_HPP_
#define ART7BY_ARM_PLANNING__PLANNING_INTERFACE_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moveit/planning_interface/move_group_interface.h"
#include "art7by_arm_planning/srv/joint_space_plan.hpp"
#include "art7by_arm_planning/srv/cartesian_space_plan.hpp"

#include <mutex>
#include <string>
#include <vector>
#include <unordered_map>

namespace art7by_arm_planning {

class PlanningInterfaceNode : public rclcpp::Node {
public:
    explicit PlanningInterfaceNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    
    void delayed_initialization();
    void init_move_group();
    void create_planning_services();

    void joint_space_plan_callback(
        const std::shared_ptr<art7by_arm_planning::srv::JointSpacePlan::Request> req,
        std::shared_ptr<art7by_arm_planning::srv::JointSpacePlan::Response> res);

    void cartesian_space_plan_callback(
        const std::shared_ptr<art7by_arm_planning::srv::CartesianSpacePlan::Request> req,
        std::shared_ptr<art7by_arm_planning::srv::CartesianSpacePlan::Response> res);

    bool check_joint_limits(const std::string& group_name, const std::vector<double>& target_rads);
    
    trajectory_msgs::msg::JointTrajectory rad_to_pulse(const trajectory_msgs::msg::JointTrajectory& rad_traj);
    
    bool smoothTrajectoryParameterization(
        moveit::planning_interface::MoveGroupInterface::Plan& plan,
        const std::string& group_name);

    trajectory_msgs::msg::JointTrajectory optimize_trajectory_for_execution(
        const trajectory_msgs::msg::JointTrajectory& input_traj);

    bool execute_optimized_trajectory(const trajectory_msgs::msg::JointTrajectory& optimized_traj);

    // Member variables
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr transformed_joint_state_pub_;
    rclcpp::Node::SharedPtr move_group_internal_node_;
    rclcpp::TimerBase::SharedPtr init_timer_;
    
    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr traj_action_client_;
    
    rclcpp::Service<art7by_arm_planning::srv::JointSpacePlan>::SharedPtr joint_plan_srv_;
    rclcpp::Service<art7by_arm_planning::srv::CartesianSpacePlan>::SharedPtr cartesian_plan_srv_;

    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_left_;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_right_;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_dual_;

    std::string urdf_;
    std::string srdf_;
    
    std::mutex joint_mutex_;
    std::unordered_map<std::string, double> current_joint_rads_;
    sensor_msgs::msg::JointState latest_transformed_joint_state_;
};

} // namespace art7by_arm_planning

#endif // ART7BY_ARM_PLANNING__PLANNING_INTERFACE_NODE_HPP_
