#include "art7by_arm_planning/planning_interface_node.hpp"
#include "moveit/planning_interface/planning_interface.h"
#include "moveit/robot_model/joint_model_group.h"
#include "moveit/robot_model/robot_model.h"
#include "moveit/robot_state/robot_state.h"
#include "moveit/trajectory_processing/time_optimal_trajectory_generation.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"



// 标准库
#include <thread>
#include <functional>
#include <cmath>
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <limits>
#include <iomanip>

using namespace std::placeholders;
using namespace std::chrono_literals;

namespace art7by_arm_planning {

// ==================== 项目专属配置常量（不变）===================
const std::string PARAM_NAME_URDF = "robot_description";
const std::string PARAM_NAME_SRDF = "robot_description_semantic";
const std::chrono::milliseconds INIT_DELAY_MS = 1000ms;
const std::string PLANNING_GROUP_LEFT = "left_arm";    
const std::string PLANNING_GROUP_RIGHT = "right_arm"; 
const std::string PLANNING_GROUP_DUAL = "dual_arm";  

// 末端执行器链接名（与 SRDF 中 tip_link 保持一致）
// art7by_arm.srdf 中:
//   <chain base_link="xiongqiang_Link" tip_link="left_end_effector"/>
//   <chain base_link="xiongqiang_Link" tip_link="right_end_effector"/>
const std::string EE_LINK_LEFT = "left_end_effector";
const std::string EE_LINK_RIGHT = "right_end_effector";

// 关节名修改为与响应一致：left_joint1/left_joint2/right_joint1/right_joint2
const std::unordered_map<std::string, std::vector<std::string>> JOINT_NAME_MAP = {
    {PLANNING_GROUP_LEFT, {"left_joint1","left_joint2","left_joint3","left_joint4","left_joint5","left_joint6","left_joint7"}},
    {PLANNING_GROUP_RIGHT, {"right_joint1","right_joint2","right_joint3","right_joint4","right_joint5","right_joint6","right_joint7"}},
    {PLANNING_GROUP_DUAL, {"left_joint1","left_joint2","left_joint3","left_joint4","left_joint5","left_joint6","left_joint7", "right_joint1","right_joint2","right_joint3","right_joint4","right_joint5","right_joint6","right_joint7"}}
};

// 其他常量（不变）
const double VEL_SCALING_FACTOR = 0.3;    
const double ACC_SCALING_FACTOR = 0.3;    
const double DEFAULT_MAX_VEL = 1.0;       
const double DEFAULT_MAX_ACC = 1.5;       
const double GEAR_RATIO = 1.0;          
const double ENCODER_RESOLUTION = 131072.0; 
const double RAD_TO_PULSE = (GEAR_RATIO * ENCODER_RESOLUTION) / (2 * M_PI);
const double PULSE_TO_RAD = 1.0 / RAD_TO_PULSE;
const double JOINT_LIMIT_TOLERANCE = 1e-3;    
const double EXEC_TIMEOUT = 30.0;             
const double POS_TOLERANCE = 0.01;            
const double TRAJ_DUP_THRESHOLD = 1e-4;       
// 笛卡尔规划参数
const double CARTESIAN_STEP_SIZE = 0.01;  // 笛卡尔插值步长（米）
const double CARTESIAN_JUMP_THRESHOLD = 0.0; // 跳跃阈值（0表示不允许跳跃）

// 关节限位表（适配新关节名）
const std::unordered_map<std::string, std::pair<double, double>> JOINT_LIMITS = {
    {"left_joint1", {-3.0543, 3.0543}},
    {"left_joint2", {-2.0071286, 2.0071286}},
    {"left_joint3", {-3.0543, 3.0543}},
    {"left_joint4", {-0.6981317, 2.0943951}},
    {"left_joint5", {-3.0543, 3.0543}},
    {"left_joint6", {-1.3089969, 1.3089969}},
    {"left_joint7", {-3.0543, 3.0543}},
    {"right_joint1", {-3.0543, 3.0543}},
    {"right_joint2", {-2.0071286, 2.0071286}},
    {"right_joint3", {-3.0543, 3.0543}},
    {"right_joint4", {-0.6981317, 2.0943951}},
    {"right_joint5", {-3.0543, 3.0543}},
    {"right_joint6", {-1.3089969, 1.3089969}},
    {"right_joint7", {-3.0543, 3.0543}},
};

// ==================== 辅助函数（修改笛卡尔请求打印函数）===================
void print_trajectory_info(const rclcpp::Logger& logger, const std::string& traj_name,
                          const trajectory_msgs::msg::JointTrajectory& traj) {
    RCLCPP_INFO(logger, "===== %s 信息 =====", traj_name.c_str());
    std::string joint_names_str;
    for (size_t i = 0; i < traj.joint_names.size(); ++i) {
        joint_names_str += traj.joint_names[i];
        if (i != traj.joint_names.size() - 1) joint_names_str += ",";
    }
    RCLCPP_INFO(logger, "关节名: %s", joint_names_str.c_str());
    RCLCPP_INFO(logger, "轨迹点数量: %zu", traj.points.size());
    RCLCPP_INFO(logger, "header.stamp: sec=%d, nsec=%d", traj.header.stamp.sec, traj.header.stamp.nanosec);
    RCLCPP_INFO(logger, "header.frame_id: %s", traj.header.frame_id.c_str());

    if (!traj.points.empty()) {
        RCLCPP_INFO(logger, "所有轨迹点详细信息:");
        for (size_t idx = 0; idx < traj.points.size(); ++idx) {
            const auto& point = traj.points[idx];
            RCLCPP_INFO(logger, "轨迹点[%zu]:", idx);
            
            std::string positions_str = "  positions: [";
            for (size_t j = 0; j < point.positions.size(); ++j) {
                positions_str += std::to_string(point.positions[j]);
                if (j != point.positions.size() - 1) positions_str += ", ";
            }
            positions_str += "]";
            RCLCPP_INFO(logger, "%s", positions_str.c_str());

            std::string velocities_str = "  velocities: [";
            for (size_t j = 0; j < point.velocities.size(); ++j) {
                velocities_str += std::to_string(point.velocities[j]);
                if (j != point.velocities.size() - 1) velocities_str += ", ";
            }
            velocities_str += "]";
            RCLCPP_INFO(logger, "%s", velocities_str.c_str());

            std::string accelerations_str = "  accelerations: [";
            for (size_t j = 0; j < point.accelerations.size(); ++j) {
                accelerations_str += std::to_string(point.accelerations[j]);
                if (j != point.accelerations.size() - 1) accelerations_str += ", ";
            }
            accelerations_str += "]";
            RCLCPP_INFO(logger, "%s", accelerations_str.c_str());

            RCLCPP_INFO(logger, "  time_from_start: sec=%d, nanosec=%d",
                        point.time_from_start.sec, point.time_from_start.nanosec);
        }
    }
    RCLCPP_INFO(logger, "=======================\n");
}

void print_totg_config(const rclcpp::Logger& logger,
                      const std::unordered_map<std::string, double>& vel_limits,
                      const std::unordered_map<std::string, double>& acc_limits) {
    RCLCPP_INFO(logger, "===== TO TG 参数化配置 =====");
    for (const auto& [joint, vel] : vel_limits) {
        RCLCPP_INFO(logger, "关节[%s]: 最大速度=%.4f rad/s, 最大加速度=%.4f rad/s²",
                    joint.c_str(), vel, acc_limits.at(joint));
    }
    RCLCPP_INFO(logger, "=======================\n");
}

void print_joint_service_request(const rclcpp::Logger& logger,
                          const art7by_arm_planning::srv::JointSpacePlan::Request& req) {
    RCLCPP_INFO(logger, "===== 收到关节空间规划请求 =====");
    RCLCPP_INFO(logger, "臂选择: %s", req.arm.c_str());
    RCLCPP_INFO(logger, "输入模式: %s", req.input_mode.c_str());

    std::ostringstream joint_stream;
    if (req.input_mode == "relative_angle") {
        joint_stream << "目标关节值（相对角度）: [";
        for (size_t i = 0; i < req.target_joints.size(); ++i) {
            joint_stream << std::fixed << std::setprecision(4) << req.target_joints[i];
            if (i != req.target_joints.size() - 1) joint_stream << ", ";
        }
    } else {
        joint_stream << "目标关节值（绝对弧度）: [";
        for (size_t i = 0; i < req.target_rads.size(); ++i) {
            joint_stream << std::fixed << std::setprecision(4) << req.target_rads[i];
            if (i != req.target_rads.size() - 1) joint_stream << ", ";
        }
    }
    joint_stream << "]";
    RCLCPP_INFO(logger, "%s", joint_stream.str().c_str());
    RCLCPP_INFO(logger, "=======================\n");
}

// 修改：移除frame_id相关打印
void print_cartesian_service_request(
    const rclcpp::Logger& logger,
    const srv::CartesianSpacePlan::Request& req)
{
    RCLCPP_INFO(logger, "===== 笛卡尔空间规划请求信息 =====");
    RCLCPP_INFO(logger, "臂选择: %s", req.arm.c_str());
    
    // 根据 arm 参数区分打印不同的目标位姿
    if (req.arm == "left")
    {
        RCLCPP_INFO(logger, "左臂目标位置: x=%.3f, y=%.3f, z=%.3f (m)",
                    req.left_target_position.x,
                    req.left_target_position.y,
                    req.left_target_position.z);
        RCLCPP_INFO(logger, "左臂目标姿态: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
                    req.left_target_orientation.x,
                    req.left_target_orientation.y,
                    req.left_target_orientation.z,
                    req.left_target_orientation.w);
    }
    else if (req.arm == "right")
    {
        RCLCPP_INFO(logger, "右臂目标位置: x=%.3f, y=%.3f, z=%.3f (m)",
                    req.right_target_position.x,
                    req.right_target_position.y,
                    req.right_target_position.z);
        RCLCPP_INFO(logger, "右臂目标姿态: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
                    req.right_target_orientation.x,
                    req.right_target_orientation.y,
                    req.right_target_orientation.z,
                    req.right_target_orientation.w);
    }
    else if (req.arm == "dual")
    {
        RCLCPP_INFO(logger, "左臂目标位置: x=%.3f, y=%.3f, z=%.3f (m)",
                    req.left_target_position.x,
                    req.left_target_position.y,
                    req.left_target_position.z);
        RCLCPP_INFO(logger, "左臂目标姿态: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
                    req.left_target_orientation.x,
                    req.left_target_orientation.y,
                    req.left_target_orientation.z,
                    req.left_target_orientation.w);
        RCLCPP_INFO(logger, "右臂目标位置: x=%.3f, y=%.3f, z=%.3f (m)",
                    req.right_target_position.x,
                    req.right_target_position.y,
                    req.right_target_position.z);
        RCLCPP_INFO(logger, "右臂目标姿态: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
                    req.right_target_orientation.x,
                    req.right_target_orientation.y,
                    req.right_target_orientation.z,
                    req.right_target_orientation.w);
    }
    
    RCLCPP_INFO(logger, "避障使能: %s", req.avoid_collision ? "是" : "否");
    RCLCPP_INFO(logger, "====================================\n");
}

// ==================== 类定义（不变）===================
PlanningInterfaceNode::PlanningInterfaceNode(const rclcpp::NodeOptions& options) 
    : Node("planning_interface_node", options),
      urdf_(""),
      srdf_(""),
      move_group_left_(nullptr),
      move_group_right_(nullptr),
      move_group_dual_(nullptr)
{
    RCLCPP_INFO(get_logger(), "【1/6】规划接口节点启动，初始化基础组件");

    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states",
        10,
        std::bind(&PlanningInterfaceNode::joint_state_callback, this, _1)
    );

    transformed_joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
        "/transformed_joint_states",
        10
    );

    move_group_internal_node_ = rclcpp::Node::make_shared("move_group_internal_node", "");
    RCLCPP_INFO(get_logger(), "MoveGroup独立节点创建成功: %s", move_group_internal_node_->get_name());

    init_timer_ = this->create_wall_timer(
        INIT_DELAY_MS,
        std::bind(&PlanningInterfaceNode::delayed_initialization, this)
    );

    RCLCPP_INFO(get_logger(), "【2/6】基础组件初始化完成，等待延迟回调");
}

void PlanningInterfaceNode::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(joint_mutex_);
    sensor_msgs::msg::JointState transformed_msg;
    transformed_msg.header = msg->header;
    transformed_msg.name.reserve(msg->name.size());
    transformed_msg.position.reserve(msg->position.size());
    transformed_msg.velocity = msg->velocity;
    transformed_msg.effort = msg->effort;

    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
        const std::string& joint_name = msg->name[i];
        bool is_target_joint = false;
        for (const auto& [_, joint_list] : JOINT_NAME_MAP) {
            if (std::find(joint_list.begin(), joint_list.end(), joint_name) != joint_list.end()) {
                is_target_joint = true;
                break;
            }
        }
        if (!is_target_joint) continue;

        double rad_val = msg->position[i];
        current_joint_rads_[joint_name] = rad_val;

        transformed_msg.name.push_back(joint_name);
        transformed_msg.position.push_back(rad_val);

        // RCLCPP_INFO(get_logger(), "关节[%s]状态更新: 弧度=%.4f",
        //             joint_name.c_str(), rad_val);
    }

    if (!transformed_msg.name.empty()) {
        transformed_joint_state_pub_->publish(transformed_msg);
        latest_transformed_joint_state_ = transformed_msg;
    }
}

bool PlanningInterfaceNode::check_joint_limits(const std::string& group_name, const std::vector<double>& target_rads) {
    if (!JOINT_NAME_MAP.count(group_name)) {
        RCLCPP_ERROR(get_logger(), "未知规划组: %s", group_name.c_str());
        return false;
    }
    const auto& joint_list = JOINT_NAME_MAP.at(group_name);
    if (joint_list.size() != target_rads.size()) {
        RCLCPP_ERROR(get_logger(), "关节数量不匹配: 规划组[%s]需%zu个关节，实际传入%zu个",
                    group_name.c_str(), joint_list.size(), target_rads.size());
        return false;
    }

    for (size_t i = 0; i < joint_list.size(); ++i) {
        const std::string& joint_name = joint_list[i];
        const auto& [min_limit, max_limit] = JOINT_LIMITS.at(joint_name);
        double target_val = target_rads[i];

        if (target_val < (min_limit - JOINT_LIMIT_TOLERANCE) || target_val > (max_limit + JOINT_LIMIT_TOLERANCE)) {
            RCLCPP_ERROR(get_logger(), "关节[%s]目标值超限: 目标=%.4f, 限位=[%.4f, %.4f]",
                        joint_name.c_str(), target_val, min_limit, max_limit);
            return false;
        }
    }
    RCLCPP_INFO(get_logger(), "规划组[%s]关节限位检查通过", group_name.c_str());
    return true;
}

trajectory_msgs::msg::JointTrajectory PlanningInterfaceNode::rad_to_pulse(const trajectory_msgs::msg::JointTrajectory& rad_traj) {
    // 仿真模式下，ros2_control 的 JointTrajectoryController 期望弧度单位
    // 因此不再进行弧度→脉冲的转换，直接下发弧度轨迹
    RCLCPP_INFO(get_logger(), "仿真模式: 直接使用弧度轨迹下发控制器（不做弧度→脉冲转换）");
    print_trajectory_info(get_logger(), "控制器执行轨迹（弧度）", rad_traj);
    return rad_traj;
}

bool PlanningInterfaceNode::smoothTrajectoryParameterization(
    moveit::planning_interface::MoveGroupInterface::Plan& plan,
    const std::string& group_name) {

    moveit::planning_interface::MoveGroupInterface* target_group = nullptr;
    if (group_name == PLANNING_GROUP_LEFT) target_group = move_group_left_.get();
    else if (group_name == PLANNING_GROUP_RIGHT) target_group = move_group_right_.get();
    else if (group_name == PLANNING_GROUP_DUAL) target_group = move_group_dual_.get();
    if (!target_group) {
        RCLCPP_ERROR(get_logger(), "规划组[%s]未初始化", group_name.c_str());
        return false;
    }

    const moveit::core::RobotModelConstPtr& robot_model = target_group->getRobotModel();
    const moveit::core::JointModelGroup* jmg = robot_model->getJointModelGroup(group_name);
    if (!robot_model || !jmg) {
        RCLCPP_ERROR(get_logger(), "机器人模型或关节组获取失败");
        return false;
    }

    moveit::core::RobotStatePtr current_state = target_group->getCurrentState();
    if (!current_state) {
        RCLCPP_WARN(get_logger(), "当前关节状态为空，使用默认状态");
        current_state = std::make_shared<moveit::core::RobotState>(robot_model);
        current_state->setToDefaultValues();
    }
    robot_trajectory::RobotTrajectory rt(robot_model, jmg);
    rt.setRobotTrajectoryMsg(*current_state, plan.trajectory_.joint_trajectory);

    std::unordered_map<std::string, double> joint_vel_limits;
    std::unordered_map<std::string, double> joint_acc_limits;
    const auto& joint_models = jmg->getActiveJointModels();

    for (const auto* jm : joint_models) {
        const std::string& joint_name = jm->getName();
        double max_vel = DEFAULT_MAX_VEL * VEL_SCALING_FACTOR;
        double max_acc = DEFAULT_MAX_ACC * ACC_SCALING_FACTOR;
        if (jm->getVariableBounds().size() > 0) {
            if (jm->getVariableBounds()[0].max_velocity_ > 0) {
                max_vel = jm->getVariableBounds()[0].max_velocity_ * VEL_SCALING_FACTOR;
            }
            if (jm->getVariableBounds()[0].max_acceleration_ > 0) {
                max_acc = jm->getVariableBounds()[0].max_acceleration_ * ACC_SCALING_FACTOR;
            }
        }
        max_vel = std::max(max_vel, 0.01);
        max_acc = std::max(max_acc, 0.01);

        joint_vel_limits[joint_name] = max_vel;
        joint_acc_limits[joint_name] = max_acc;
    }

    print_totg_config(get_logger(), joint_vel_limits, joint_acc_limits);

    trajectory_processing::TimeOptimalTrajectoryGeneration totg;
    bool success = totg.computeTimeStamps(rt, joint_vel_limits, joint_acc_limits);
    if (!success) {
        RCLCPP_WARN(get_logger(), "关节独立极限参数化失败，降级为全局缩放系数");
        success = totg.computeTimeStamps(rt, VEL_SCALING_FACTOR, ACC_SCALING_FACTOR);
    }
    if (!success) {
        RCLCPP_ERROR(get_logger(), "TO TG轨迹参数化失败");
        return false;
    }

    moveit_msgs::msg::RobotTrajectory rt_msg;
    rt.getRobotTrajectoryMsg(rt_msg);
    plan.trajectory_ = rt_msg;

    print_trajectory_info(get_logger(), "TO TG参数化后轨迹（弧度）", plan.trajectory_.joint_trajectory);

    RCLCPP_INFO(get_logger(), "TO TG轨迹参数化成功: 轨迹点数量=%zu",
                plan.trajectory_.joint_trajectory.points.size());
    return true;
}

trajectory_msgs::msg::JointTrajectory PlanningInterfaceNode::optimize_trajectory_for_execution(
    const trajectory_msgs::msg::JointTrajectory& input_traj) {
    const double MIN_STEP = 0.01;
    size_t joint_count = input_traj.joint_names.size();
    trajectory_msgs::msg::JointTrajectory optimized_traj = input_traj;

    RCLCPP_INFO(get_logger(), "===== 轨迹优化前（输入）信息 =====");
    RCLCPP_INFO(get_logger(), "输入轨迹点数: %zu", input_traj.points.size());
    auto duration_to_sec = [](const builtin_interfaces::msg::Duration& dur) {
        return static_cast<double>(dur.sec) + static_cast<double>(dur.nanosec) / 1e9;
    };
    if (!input_traj.points.empty()) {
        RCLCPP_INFO(get_logger(), "输入轨迹总时长: %.3fs", duration_to_sec(input_traj.points.back().time_from_start));
    }
    RCLCPP_INFO(get_logger(), "================================\n");

    if (!optimized_traj.points.empty()) {
        double last_time = 0.0;
        optimized_traj.points[0].time_from_start = rclcpp::Duration::from_seconds(0.0);

        for (size_t i = 1; i < optimized_traj.points.size(); ++i) {
            auto& curr_point = optimized_traj.points[i];
            double prev_sec = duration_to_sec(optimized_traj.points[i-1].time_from_start);
            double curr_time = prev_sec + MIN_STEP;
            double original_time = duration_to_sec(curr_point.time_from_start);

            if (original_time > curr_time) curr_time = original_time;
            curr_point.time_from_start = rclcpp::Duration::from_seconds(curr_time);
            last_time = curr_time;
        }

        RCLCPP_INFO(get_logger(), "轨迹时间校准完成：总时长=%.3fs，校准后点数=%zu（保留所有原始点）",
                    last_time, optimized_traj.points.size());
    }

    optimized_traj.header.stamp = rclcpp::Time(0);
    // 与 SRDF 中 left_arm/right_arm 的 planning_frame 一致
    optimized_traj.header.frame_id = "xiongqiang_Link"; // 固定规划帧

    if (!optimized_traj.points.empty()) {
        auto& last_point = optimized_traj.points.back();
        last_point.velocities.assign(joint_count, 0.0);
        last_point.accelerations.assign(joint_count, 0.0);
        RCLCPP_INFO(get_logger(), "轨迹终点处理：速度/加速度已归零");
    }

    print_trajectory_info(get_logger(), "优化后轨迹（弧度）", optimized_traj);

    RCLCPP_INFO(get_logger(), "轨迹优化完成：原点数=%zu → 优化后点数=%zu（保留所有点，仅校准时间）",
                input_traj.points.size(), optimized_traj.points.size());
    return optimized_traj;
}

bool PlanningInterfaceNode::execute_optimized_trajectory(const trajectory_msgs::msg::JointTrajectory& optimized_traj) {
    using FollowJTP = control_msgs::action::FollowJointTrajectory;
    using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJTP>;

    if (optimized_traj.points.empty() || optimized_traj.joint_names.empty()) {
        RCLCPP_WARN(get_logger(), "空轨迹或无关节名，无需执行");
        return true;
    }
    size_t joint_count = optimized_traj.joint_names.size();
    for (const auto& point : optimized_traj.points) {
        if (point.positions.size() != joint_count || 
            point.velocities.size() != joint_count || 
            point.accelerations.size() != joint_count) {
            RCLCPP_ERROR(get_logger(), "轨迹点参数与关节数不匹配（关节数=%zu）", joint_count);
            return false;
        }
    }

    auto duration_to_sec = [](const builtin_interfaces::msg::Duration& dur) {
        return static_cast<double>(dur.sec) + static_cast<double>(dur.nanosec) / 1e9;
    };
    double first_sec = duration_to_sec(optimized_traj.points[0].time_from_start);
    if (fabs(first_sec - 0.0) > 1e-6) {
        RCLCPP_WARN(get_logger(), "轨迹起点时间非0（%.3fs），自动校准为0", first_sec);
        const_cast<trajectory_msgs::msg::JointTrajectoryPoint&>(optimized_traj.points[0]).time_from_start = rclcpp::Duration::from_seconds(0.0);
    }

    double last_time = 0.0;
    for (size_t i = 0; i < optimized_traj.points.size(); ++i) {
        double curr_time = duration_to_sec(optimized_traj.points[i].time_from_start);
        if (curr_time < last_time - 1e-6) {
            RCLCPP_ERROR(get_logger(), "轨迹时间不递增：第%zu点时间=%.3fs < 第%zu点时间=%.3fs",
                        i, curr_time, i-1, last_time);
            return false;
        }
        last_time = curr_time;
    }

    if (!traj_action_client_ || !traj_action_client_->action_server_is_ready()) {
        RCLCPP_ERROR(get_logger(), "ros2_control Action服务器未就绪");
        return false;
    }

    auto goal = FollowJTP::Goal();
    goal.trajectory = optimized_traj;
    goal.goal_time_tolerance = rclcpp::Duration::from_seconds(0.5);
    goal.path_tolerance.resize(joint_count);
    for (size_t j = 0; j < joint_count; ++j) {
        // 仿真中控制器使用弧度单位，路径容差直接使用弧度
        goal.path_tolerance[j].position = POS_TOLERANCE;
    }

    RCLCPP_INFO(get_logger(), "===== 下发控制器轨迹关键信息 =====");
    RCLCPP_INFO(get_logger(), "关节数=%zu，点数=%zu，总时长=%.3fs，stamp=%d",
                joint_count, optimized_traj.points.size(), last_time, optimized_traj.header.stamp.sec);
    RCLCPP_INFO(get_logger(), "位置容差（脉冲）=%.0f", POS_TOLERANCE * RAD_TO_PULSE);
    RCLCPP_INFO(get_logger(), "================================\n");

    bool exec_success = false;
    auto send_goal_options = rclcpp_action::Client<FollowJTP>::SendGoalOptions();
    send_goal_options.result_callback = [this, &exec_success](const GoalHandle::WrappedResult& result) {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                exec_success = true;
                RCLCPP_INFO(this->get_logger(), "轨迹执行成功");
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "轨迹执行中止：%s", 
                            static_cast<const FollowJTP::Result&>(*result.result).error_string.c_str());
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(), "轨迹执行被取消");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "轨迹执行未知错误：ros2control未响应");
                break;
        }
    };

    auto goal_handle_future = traj_action_client_->async_send_goal(goal, send_goal_options);

    auto start_time = rclcpp::Clock().now();
    while (rclcpp::ok()) {
        auto status = goal_handle_future.wait_for(std::chrono::milliseconds(100));
        if (status == std::future_status::ready) {
            break;
        }
        if ((rclcpp::Clock().now() - start_time).seconds() > EXEC_TIMEOUT) {
            RCLCPP_ERROR(get_logger(), "轨迹执行超时（%fs）：ros2control未响应", EXEC_TIMEOUT);
            return false;
        }
    }

    if (!goal_handle_future.valid()) {
        RCLCPP_ERROR(get_logger(), "目标未来状态无效");
        return false;
    }

    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) {
        RCLCPP_ERROR(get_logger(), "Action服务器拒绝接收轨迹：ros2control未响应");
        return false;
    }

    return exec_success;
}

void PlanningInterfaceNode::delayed_initialization() {
    RCLCPP_INFO(get_logger(), "【3/6】开始延迟初始化");
    init_timer_->cancel();

    if (!this->get_parameter(PARAM_NAME_URDF, urdf_) || urdf_.empty()) {
        RCLCPP_ERROR(get_logger(), "URDF参数缺失或为空");
        rclcpp::shutdown();
        return;
    }
    if (!this->get_parameter(PARAM_NAME_SRDF, srdf_) || srdf_.empty()) {
        RCLCPP_ERROR(get_logger(), "SRDF参数缺失或为空");
        rclcpp::shutdown();
        return;
    }
    RCLCPP_INFO(get_logger(), "URDF/SRDF参数加载成功: URDF长度=%zu, SRDF长度=%zu",
                urdf_.size(), srdf_.size());

    rcl_interfaces::msg::ParameterDescriptor urdf_desc;
    urdf_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
    urdf_desc.description = "URDF robot description";
    move_group_internal_node_->declare_parameter(PARAM_NAME_URDF, "", urdf_desc);
    
    rcl_interfaces::msg::ParameterDescriptor srdf_desc;
    srdf_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
    srdf_desc.description = "SRDF robot semantic description";
    move_group_internal_node_->declare_parameter(PARAM_NAME_SRDF, "", srdf_desc);

    move_group_internal_node_->set_parameter(rclcpp::Parameter(PARAM_NAME_URDF, urdf_));
    move_group_internal_node_->set_parameter(rclcpp::Parameter(PARAM_NAME_SRDF, srdf_));




    init_move_group();

    // 根据 ros2_controllers.yaml 与 moveit_controllers.yaml:
    //   controller 名称为 dual_arm_controller
    //   action_ns 为 follow_joint_trajectory
    // 因此 ActionServer 完整名称为 /dual_arm_controller/follow_joint_trajectory
    traj_action_client_ = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
        this,
        "/dual_arm_controller/follow_joint_trajectory"
    );
    if (!traj_action_client_->wait_for_action_server(10s)) {
        RCLCPP_ERROR(get_logger(), "ros2_control Action服务器连接超时");
        rclcpp::shutdown();
        return;
    }
    RCLCPP_INFO(get_logger(), "ros2_control Action客户端连接成功");

    create_planning_services();

    RCLCPP_INFO(get_logger(), "【6/6】所有组件初始化完成，节点就绪");
}

void PlanningInterfaceNode::init_move_group() {
    RCLCPP_INFO(get_logger(), "【4/6】初始化MoveGroup规划组");

    try {
        moveit::planning_interface::MoveGroupInterface::Options left_opt(PLANNING_GROUP_LEFT);
        move_group_left_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
            move_group_internal_node_, left_opt
        );
        move_group_left_->setPlannerId("RRTConnectkConfigDefault");
        move_group_left_->setMaxVelocityScalingFactor(VEL_SCALING_FACTOR);
        move_group_left_->setMaxAccelerationScalingFactor(ACC_SCALING_FACTOR);
        move_group_left_->setEndEffectorLink(EE_LINK_LEFT);

        RCLCPP_INFO(get_logger(), "左臂规划帧: %s", move_group_left_->getPlanningFrame().c_str());
        RCLCPP_INFO(get_logger(), "左臂规划组初始化成功");

    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "左臂规划组初始化失败: %s", e.what());
        rclcpp::shutdown();
        return;
    }

    try {
        moveit::planning_interface::MoveGroupInterface::Options right_opt(PLANNING_GROUP_RIGHT);
        move_group_right_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
            move_group_internal_node_, right_opt
        );
        move_group_right_->setPlannerId("RRTConnectkConfigDefault");
        move_group_right_->setMaxVelocityScalingFactor(VEL_SCALING_FACTOR);
        move_group_right_->setMaxAccelerationScalingFactor(ACC_SCALING_FACTOR);
        move_group_right_->setEndEffectorLink(EE_LINK_RIGHT);
        
        RCLCPP_INFO(get_logger(), "右臂规划帧: %s", move_group_right_->getPlanningFrame().c_str());
        RCLCPP_INFO(get_logger(), "右臂规划组初始化成功");
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "右臂规划组初始化失败: %s", e.what());
        rclcpp::shutdown();
        return;
    }

    try {
        moveit::planning_interface::MoveGroupInterface::Options dual_opt(PLANNING_GROUP_DUAL);
        move_group_dual_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
            move_group_internal_node_, dual_opt
        );
        move_group_dual_->setPlannerId("RRTConnectkConfigDefault");
        move_group_dual_->setMaxVelocityScalingFactor(VEL_SCALING_FACTOR);
        move_group_dual_->setMaxAccelerationScalingFactor(ACC_SCALING_FACTOR);
        RCLCPP_INFO(get_logger(), "双臂协同组初始化成功");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "双臂协同组初始化失败: %s", e.what());
        rclcpp::shutdown();
        return;
    }

    RCLCPP_INFO(get_logger(), "【5/6】所有规划组初始化完成");
}

void PlanningInterfaceNode::create_planning_services() {
    // 关节空间规划服务
    joint_plan_srv_ = this->create_service<art7by_arm_planning::srv::JointSpacePlan>(
        "/joint_space_plan",
        std::bind(&PlanningInterfaceNode::joint_space_plan_callback, this, _1, _2)
    );

    // 笛卡尔空间规划服务（新增）
    cartesian_plan_srv_ = this->create_service<art7by_arm_planning::srv::CartesianSpacePlan>(
        "/cartesian_space_plan",
        std::bind(&PlanningInterfaceNode::cartesian_space_plan_callback, this, _1, _2)
    );

    RCLCPP_INFO(get_logger(), "规划服务创建成功: /joint_space_plan, /cartesian_space_plan");
}

void PlanningInterfaceNode::joint_space_plan_callback(
    const std::shared_ptr<art7by_arm_planning::srv::JointSpacePlan::Request> req,
    std::shared_ptr<art7by_arm_planning::srv::JointSpacePlan::Response> res) {

    RCLCPP_INFO(get_logger(), "收到关节空间规划请求: 臂=%s, 输入模式=%s",
                req->arm.c_str(), req->input_mode.c_str());

    print_joint_service_request(get_logger(), *req);

    moveit::planning_interface::MoveGroupInterface* target_group = nullptr;
    std::string group_name;
    if (req->arm == "left") {
        target_group = move_group_left_.get();
        group_name = PLANNING_GROUP_LEFT;
    } else if (req->arm == "right") {
        target_group = move_group_right_.get();
        group_name = PLANNING_GROUP_RIGHT;
    } else if (req->arm == "dual") {
        target_group = move_group_dual_.get();
        group_name = PLANNING_GROUP_DUAL;
    } else {
        res->success = false;
        res->message = "无效臂参数，仅支持left/right/dual";
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }
    if (!target_group) {
        res->success = false;
        res->message = "规划组未初始化: " + req->arm;
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    const auto& joint_list = JOINT_NAME_MAP.at(group_name);
    std::vector<double> target_rads;
    if (req->input_mode == "relative_angle") {
        if (req->target_joints.size() != joint_list.size()) {
            res->success = false;
            res->message = "相对角度数量不匹配: 期望=" + std::to_string(joint_list.size()) +
                          ", 实际=" + std::to_string(req->target_joints.size());
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }

        std::lock_guard<std::mutex> lock(joint_mutex_);
        if (current_joint_rads_.empty()) {
            res->success = false;
            res->message = "未获取到当前关节状态，无法计算相对角度";
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }

        target_rads.resize(joint_list.size());
        for (size_t i = 0; i < joint_list.size(); ++i) {
            const std::string& joint_name = joint_list[i];
            target_rads[i] = current_joint_rads_[joint_name] + req->target_joints[i];
            RCLCPP_INFO(get_logger(), "关节[%s]目标: 当前=%.4f + 相对=%.4f → 绝对=%.4f rad",
                        joint_name.c_str(), current_joint_rads_[joint_name],
                        req->target_joints[i], target_rads[i]);
        }
    } else if (req->input_mode == "absolute_rad") {
        if (req->target_rads.size() != joint_list.size()) {
            res->success = false;
            res->message = "绝对弧度数量不匹配: 期望=" + std::to_string(joint_list.size()) +
                          ", 实际=" + std::to_string(req->target_rads.size());
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }
        target_rads = req->target_rads;
    } else {
        res->success = false;
        res->message = "无效输入模式，仅支持relative_angle/absolute_rad";
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    if (!check_joint_limits(group_name, target_rads)) {
        res->success = false;
        res->message = "关节目标值超出硬件限位";
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    target_group->setJointValueTarget(joint_list, target_rads);
    target_group->setStartStateToCurrentState();
    moveit::core::MoveItErrorCode plan_result = target_group->plan(plan);
    if (plan_result != moveit::core::MoveItErrorCode::SUCCESS) {
        res->success = false;
        res->message = "轨迹规划失败: " + std::string(moveit::core::error_code_to_string(plan_result));
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    print_trajectory_info(get_logger(), "MoveIt原始规划轨迹（弧度）", plan.trajectory_.joint_trajectory);

    RCLCPP_INFO(get_logger(), "轨迹规划成功: 初始轨迹点数量=%zu",
                plan.trajectory_.joint_trajectory.points.size());

    if (!smoothTrajectoryParameterization(plan, group_name)) {
        res->success = false;
        res->message = "轨迹参数化失败，无法补全时间/速度/加速度信息";
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    auto optimized_rad_traj = optimize_trajectory_for_execution(plan.trajectory_.joint_trajectory);
    auto pulse_traj = rad_to_pulse(optimized_rad_traj);

    execute_optimized_trajectory(pulse_traj);

    res->success = true;
    res->message = req->arm + "臂规划+执行成功";
    res->trajectory = optimized_rad_traj;
    auto duration_to_sec = [](const builtin_interfaces::msg::Duration& dur) {
        return static_cast<double>(dur.sec) + static_cast<double>(dur.nanosec) / 1e9;
    };
    double total_duration = duration_to_sec(optimized_rad_traj.points.back().time_from_start);
    RCLCPP_INFO(get_logger(), "%s: 优化后轨迹点数量=%zu, 总时长=%.3fs",
                res->message.c_str(), optimized_rad_traj.points.size(), total_duration);
}

// 修改：笛卡尔规划回调（移除setPlanningFrame和setAvoidCollisions）
void PlanningInterfaceNode::cartesian_space_plan_callback(
    const std::shared_ptr<art7by_arm_planning::srv::CartesianSpacePlan::Request> req,
    std::shared_ptr<art7by_arm_planning::srv::CartesianSpacePlan::Response> res) {

    // 打印请求信息（适配双臂参数）
    RCLCPP_INFO(get_logger(), "===== 收到笛卡尔空间规划请求 =====");
    RCLCPP_INFO(get_logger(), "臂选择: %s", req->arm.c_str());
    if (req->arm == "dual") {
        RCLCPP_INFO(get_logger(), "左臂目标位置: x=%.3f, y=%.3f, z=%.3f (m)",
                    req->left_target_position.x, req->left_target_position.y, req->left_target_position.z);
        RCLCPP_INFO(get_logger(), "左臂目标姿态: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
                    req->left_target_orientation.x, req->left_target_orientation.y,
                    req->left_target_orientation.z, req->left_target_orientation.w);
        RCLCPP_INFO(get_logger(), "右臂目标位置: x=%.3f, y=%.3f, z=%.3f (m)",
                    req->right_target_position.x, req->right_target_position.y, req->right_target_position.z);
        RCLCPP_INFO(get_logger(), "右臂目标姿态: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
                    req->right_target_orientation.x, req->right_target_orientation.y,
                    req->right_target_orientation.z, req->right_target_orientation.w);
    } else if (req->arm == "left") {
        RCLCPP_INFO(get_logger(), "目标位置: x=%.3f, y=%.3f, z=%.3f (m)",
                    req->left_target_position.x, req->left_target_position.y, req->left_target_position.z);
        RCLCPP_INFO(get_logger(), "目标姿态: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
                    req->left_target_orientation.x, req->left_target_orientation.y,
                    req->left_target_orientation.z, req->left_target_orientation.w);
    } else if (req->arm == "right") {
        RCLCPP_INFO(get_logger(), "目标位置: x=%.3f, y=%.3f, z=%.3f (m)",
                    req->right_target_position.x, req->right_target_position.y, req->right_target_position.z);
        RCLCPP_INFO(get_logger(), "目标姿态: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
                    req->right_target_orientation.x, req->right_target_orientation.y,
                    req->right_target_orientation.z, req->right_target_orientation.w);
    }
    RCLCPP_INFO(get_logger(), "避障使能: %s", req->avoid_collision ? "是" : "否");
    RCLCPP_INFO(get_logger(), "=======================\n");

    // 1. 选择规划组并初始化相关变量
    moveit::planning_interface::MoveGroupInterface* target_group = nullptr;
    std::string group_name;
    std::string ee_link_left = EE_LINK_LEFT;
    std::string ee_link_right = EE_LINK_RIGHT;

    if (req->arm == "left") {
        target_group = move_group_left_.get();
        group_name = PLANNING_GROUP_LEFT;
    } else if (req->arm == "right") {
        target_group = move_group_right_.get();
        group_name = PLANNING_GROUP_RIGHT;
    } else if (req->arm == "dual") {
        target_group = move_group_dual_.get();
        group_name = PLANNING_GROUP_DUAL;
    } else {
        res->success = false;
        res->message = "无效的臂参数，仅支持 left/right/dual";
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    // 检查规划组是否初始化成功
    if (!target_group) {
        res->success = false;
        res->message = "规划组未初始化: " + req->arm;
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    // 2. 设置目标位姿（区分单臂/双臂）
    target_group->clearPoseTargets(); // 清空之前的位姿目标
    // ===== 改动1：注释掉原有的setStartStateToCurrentState，后续手动设置 =====
    // target_group->setStartStateToCurrentState(); // 使用当前关节状态作为起始状态

    // 3. 配置规划参数（可选：设置规划时间、尝试次数）
    target_group->setPlanningTime(10.0); // 规划超时时间（秒）
    target_group->setNumPlanningAttempts(5); // 规划尝试次数
    target_group->setGoalPositionTolerance(0.01); // 位置容差（米）
    target_group->setGoalOrientationTolerance(0.05); // 姿态容差（弧度）

    // 4. 执行规划（区分笛卡尔路径规划和关节空间规划）
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    moveit::core::MoveItErrorCode plan_result;

    if (req->arm == "left") {
        // 单臂（左）：设置左臂目标位姿
        geometry_msgs::msg::Pose target_pose;
        target_pose.position = req->left_target_position;
        target_pose.orientation = req->left_target_orientation;
        target_group->setPoseTarget(target_pose, ee_link_left);
        RCLCPP_INFO(get_logger(), "已设置左臂目标位姿（参考帧：%s）", target_group->getPlanningFrame().c_str());
        
        // 获取当前末端执行器位姿用于调试
        moveit::core::RobotStatePtr current_state = target_group->getCurrentState();
        if (current_state) {
            const Eigen::Isometry3d& current_ee_pose = current_state->getGlobalLinkTransform(ee_link_left);
            Eigen::Vector3d current_pos = current_ee_pose.translation();
            RCLCPP_INFO(get_logger(), "当前末端执行器位置（%s）: x=%.3f, y=%.3f, z=%.3f", 
                       ee_link_left.c_str(), current_pos.x(), current_pos.y(), current_pos.z());
            RCLCPP_INFO(get_logger(), "目标位置: x=%.3f, y=%.3f, z=%.3f", 
                       target_pose.position.x, target_pose.position.y, target_pose.position.z);
            
            // 验证目标位姿是否可达（通过IK检查）
            moveit::core::RobotStatePtr test_state(new moveit::core::RobotState(*current_state));
            const moveit::core::JointModelGroup* jmg = test_state->getJointModelGroup(PLANNING_GROUP_LEFT);
            bool ik_success = test_state->setFromIK(jmg, target_pose, ee_link_left, 10.0); // 10秒超时
            if (!ik_success) {
                res->success = false;
                res->message = "目标位姿不可达（逆运动学求解失败），无法进行笛卡尔路径规划";
                RCLCPP_ERROR(get_logger(), res->message.c_str());
                return;
            }
            RCLCPP_INFO(get_logger(), "目标位姿IK验证成功，可以进行笛卡尔路径规划");
        } else {
            RCLCPP_WARN(get_logger(), "无法从 MoveGroup 获取当前状态，使用缓存的关节状态初始化");
            // 从机器人模型创建新的状态
            const moveit::core::RobotModelConstPtr& robot_model = target_group->getRobotModel();
            current_state = std::make_shared<moveit::core::RobotState>(robot_model);
            current_state->setToDefaultValues();

            // 使用缓存的 current_joint_rads_ 更新状态
            std::lock_guard<std::mutex> lock(joint_mutex_);
            if (!current_joint_rads_.empty()) {
                for (const auto& [joint_name, joint_value] : current_joint_rads_) {
                    const moveit::core::JointModel* joint_model = current_state->getJointModel(joint_name);
                    if (joint_model) {
                        double value = joint_value;
                        current_state->setJointPositions(joint_model, &value);
                    }
                }
                current_state->update(); // 必须更新状态以应用关节值
                RCLCPP_INFO(get_logger(), "已使用缓存的关节状态初始化机器人状态");
            } else {
                RCLCPP_ERROR(get_logger(), "关节状态缓存为空，无法初始化机器人状态");
                res->success = false;
                res->message = "无法获取当前机器人状态，且关节状态缓存为空";
                return;
            }

            // ===== 改动2：手动验证IK，并设置为MoveGroup的起始状态 =====
            // 验证目标位姿是否可达
            moveit::core::RobotStatePtr test_state(new moveit::core::RobotState(*current_state));
            const moveit::core::JointModelGroup* jmg = test_state->getJointModelGroup(PLANNING_GROUP_LEFT);
            bool ik_success = test_state->setFromIK(jmg, target_pose, ee_link_left, 10.0);
            if (!ik_success) {
                res->success = false;
                res->message = "目标位姿不可达（逆运动学求解失败），无法进行笛卡尔路径规划";
                RCLCPP_ERROR(get_logger(), res->message.c_str());
                return;
            }
            RCLCPP_INFO(get_logger(), "目标位姿IK验证成功，可以进行笛卡尔路径规划");

            // 设置为MoveGroup的起始状态
            target_group->setStartState(*current_state);
        }

        // ===== 改动3：如果current_state有效，也设置为MoveGroup的起始状态 =====
        if (current_state) {
            target_group->setStartState(*current_state);
        }
        
        // 单臂：笛卡尔路径规划（生成直线轨迹）
        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(target_pose);

        // 计算笛卡尔路径
        double fraction = target_group->computeCartesianPath(
            waypoints,
            CARTESIAN_STEP_SIZE,    // 插值步长（米）
            CARTESIAN_JUMP_THRESHOLD, // 跳跃阈值（0表示不允许跳跃）
            plan.trajectory_,
            req->avoid_collision); // 使用请求中的避障参数

        RCLCPP_INFO(get_logger(), "笛卡尔路径规划完成，路径完成率: %.2f", fraction);

        // 检查路径完成率
        if (fraction < 0.9) {
            res->success = false;
            res->message = "笛卡尔路径规划失败，完成率仅为: " + std::to_string(fraction) + 
                          "（可能原因：目标位姿不可达、路径碰撞或超出工作空间）";
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }

        plan_result = moveit::core::MoveItErrorCode::SUCCESS;
    } else if (req->arm == "right") {
        // 单臂（右）：设置右臂目标位姿
        geometry_msgs::msg::Pose target_pose;
        target_pose.position = req->right_target_position;
        target_pose.orientation = req->right_target_orientation;
        target_group->setPoseTarget(target_pose, ee_link_right);
        RCLCPP_INFO(get_logger(), "已设置右臂目标位姿（参考帧：%s）", target_group->getPlanningFrame().c_str());
        
        // 获取当前末端执行器位姿用于调试
        moveit::core::RobotStatePtr current_state = target_group->getCurrentState();
        if (current_state) {
            const Eigen::Isometry3d& current_ee_pose = current_state->getGlobalLinkTransform(ee_link_right);
            Eigen::Vector3d current_pos = current_ee_pose.translation();
            RCLCPP_INFO(get_logger(), "当前末端执行器位置（%s）: x=%.3f, y=%.3f, z=%.3f", 
                       ee_link_right.c_str(), current_pos.x(), current_pos.y(), current_pos.z());
            RCLCPP_INFO(get_logger(), "目标位置: x=%.3f, y=%.3f, z=%.3f", 
                       target_pose.position.x, target_pose.position.y, target_pose.position.z);
            
            // 验证目标位姿是否可达（通过IK检查）
            moveit::core::RobotStatePtr test_state(new moveit::core::RobotState(*current_state));
            const moveit::core::JointModelGroup* jmg = test_state->getJointModelGroup(PLANNING_GROUP_RIGHT);
            bool ik_success = test_state->setFromIK(jmg, target_pose, ee_link_right, 10.0); // 10秒超时
            if (!ik_success) {
                res->success = false;
                res->message = "目标位姿不可达（逆运动学求解失败），无法进行笛卡尔路径规划";
                RCLCPP_ERROR(get_logger(), res->message.c_str());
                return;
            }
            RCLCPP_INFO(get_logger(), "目标位姿IK验证成功，可以进行笛卡尔路径规划");
        } else {
            RCLCPP_WARN(get_logger(), "无法从 MoveGroup 获取当前状态，使用缓存的关节状态初始化");
            // 从机器人模型创建新的状态
            const moveit::core::RobotModelConstPtr& robot_model = target_group->getRobotModel();
            current_state = std::make_shared<moveit::core::RobotState>(robot_model);
            current_state->setToDefaultValues();

            // 使用缓存的 current_joint_rads_ 更新状态
            std::lock_guard<std::mutex> lock(joint_mutex_);
            if (!current_joint_rads_.empty()) {
                for (const auto& [joint_name, joint_value] : current_joint_rads_) {
                    const moveit::core::JointModel* joint_model = current_state->getJointModel(joint_name);
                    if (joint_model) {
                        double value = joint_value;
                        current_state->setJointPositions(joint_model, &value);
                    }
                }
                current_state->update(); // 必须更新状态以应用关节值
                RCLCPP_INFO(get_logger(), "已使用缓存的关节状态初始化机器人状态");
            } else {
                RCLCPP_ERROR(get_logger(), "关节状态缓存为空，无法初始化机器人状态");
                res->success = false;
                res->message = "无法获取当前机器人状态，且关节状态缓存为空";
                return;
            }

            // ===== 改动4：右臂同样添加IK验证和起始状态设置 =====
            // 验证目标位姿是否可达
            moveit::core::RobotStatePtr test_state(new moveit::core::RobotState(*current_state));
            const moveit::core::JointModelGroup* jmg = test_state->getJointModelGroup(PLANNING_GROUP_RIGHT);
            bool ik_success = test_state->setFromIK(jmg, target_pose, ee_link_right, 10.0);
            if (!ik_success) {
                res->success = false;
                res->message = "目标位姿不可达（逆运动学求解失败），无法进行笛卡尔路径规划";
                RCLCPP_ERROR(get_logger(), res->message.c_str());
                return;
            }
            RCLCPP_INFO(get_logger(), "目标位姿IK验证成功，可以进行笛卡尔路径规划");

            // 设置为MoveGroup的起始状态
            target_group->setStartState(*current_state);
        }

        // ===== 改动5：右臂也设置起始状态 =====
        if (current_state) {
            target_group->setStartState(*current_state);
        }
        
        // 单臂：笛卡尔路径规划（生成直线轨迹）
        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(target_pose);

        // 计算笛卡尔路径
        double fraction = target_group->computeCartesianPath(
            waypoints,
            CARTESIAN_STEP_SIZE,    // 插值步长（米）
            CARTESIAN_JUMP_THRESHOLD, // 跳跃阈值（0表示不允许跳跃）
            plan.trajectory_,
            req->avoid_collision); // 使用请求中的避障参数

        RCLCPP_INFO(get_logger(), "笛卡尔路径规划完成，路径完成率: %.2f", fraction);

        // 检查路径完成率
        if (fraction < 0.9) {
            res->success = false;
            res->message = "笛卡尔路径规划失败，完成率仅为: " + std::to_string(fraction) + 
                          "（可能原因：目标位姿不可达、路径碰撞或超出工作空间）";
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }

        plan_result = moveit::core::MoveItErrorCode::SUCCESS;
    } else if (req->arm == "dual") {
        // 双臂：分别对左右臂进行逆运动学求解，然后使用关节空间规划
        RCLCPP_INFO(get_logger(), "双臂规划：分别对左右臂进行逆运动学求解");
        
        // 获取当前机器人状态（从左臂MoveGroup获取，因为dual_arm可能无法直接获取）
        moveit::core::RobotStatePtr current_state = move_group_left_->getCurrentState();
        if (!current_state) {
            // 如果获取失败，从机器人模型创建并尝试使用缓存的关节值
            RCLCPP_WARN(get_logger(), "无法从 MoveGroup 获取当前状态，使用缓存的关节状态初始化");
            const moveit::core::RobotModelConstPtr& robot_model = target_group->getRobotModel();
            current_state = std::make_shared<moveit::core::RobotState>(robot_model);
            current_state->setToDefaultValues();
            
            // 尝试从缓存的关节状态更新
            std::lock_guard<std::mutex> lock(joint_mutex_);
            if (!current_joint_rads_.empty()) {
                for (const auto& [joint_name, joint_value] : current_joint_rads_) {
                    const moveit::core::JointModel* joint_model = current_state->getJointModel(joint_name);
                    if (joint_model) {
                        double value = joint_value; // 创建局部变量
                        current_state->setJointPositions(joint_model, &value);
                    }
                }
                current_state->update();
                RCLCPP_INFO(get_logger(), "使用缓存的关节状态初始化机器人状态");
            } else {
                RCLCPP_WARN(get_logger(), "使用默认关节状态（关节状态缓存为空）");
            }
        }

        // ===== 改动6：双臂也设置为MoveGroup的起始状态 =====
        target_group->setStartState(*current_state);
        
        // 创建用于IK求解的机器人状态
        moveit::core::RobotStatePtr left_ik_state(new moveit::core::RobotState(*current_state));
        moveit::core::RobotStatePtr right_ik_state(new moveit::core::RobotState(*current_state));
        
        // 对左臂进行逆运动学求解
        geometry_msgs::msg::Pose left_pose;
        left_pose.position = req->left_target_position;
        left_pose.orientation = req->left_target_orientation;
        
        const moveit::core::JointModelGroup* left_jmg = left_ik_state->getJointModelGroup(PLANNING_GROUP_LEFT);
        bool left_ik_success = left_ik_state->setFromIK(left_jmg, left_pose, ee_link_left);
        
        if (!left_ik_success) {
            res->success = false;
            res->message = "左臂逆运动学求解失败，目标位姿可能超出工作空间";
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }
        RCLCPP_INFO(get_logger(), "左臂逆运动学求解成功");
        
        // 对右臂进行逆运动学求解
        geometry_msgs::msg::Pose right_pose;
        right_pose.position = req->right_target_position;
        right_pose.orientation = req->right_target_orientation;
        
        const moveit::core::JointModelGroup* right_jmg = right_ik_state->getJointModelGroup(PLANNING_GROUP_RIGHT);
        bool right_ik_success = right_ik_state->setFromIK(right_jmg, right_pose, ee_link_right);
        
        if (!right_ik_success) {
            res->success = false;
            res->message = "右臂逆运动学求解失败";
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }
        RCLCPP_INFO(get_logger(), "右臂逆运动学求解成功");
        
        // 获取双臂目标关节值
        const auto& dual_joint_list = JOINT_NAME_MAP.at(PLANNING_GROUP_DUAL);
        std::vector<double> dual_target_joint_values;
        dual_target_joint_values.reserve(dual_joint_list.size());
        
        // 先添加左臂关节值（前7个）
        const auto& left_joint_list = JOINT_NAME_MAP.at(PLANNING_GROUP_LEFT);
        for (const auto& joint_name : left_joint_list) {
            const double* pos = left_ik_state->getJointPositions(joint_name);
            if (pos) {
                dual_target_joint_values.push_back(*pos);
            } else {
                res->success = false;
                res->message = "无法获取左臂关节 " + joint_name + " 的位置";
                RCLCPP_ERROR(get_logger(), res->message.c_str());
                return;
            }
        }
        
        // 再添加右臂关节值（后7个）
        const auto& right_joint_list = JOINT_NAME_MAP.at(PLANNING_GROUP_RIGHT);
        for (const auto& joint_name : right_joint_list) {
            const double* pos = right_ik_state->getJointPositions(joint_name);
            if (pos) {
                dual_target_joint_values.push_back(*pos);
            } else {
                res->success = false;
                res->message = "无法获取右臂关节 " + joint_name + " 的位置";
                RCLCPP_ERROR(get_logger(), res->message.c_str());
                return;
            }
        }
        
        RCLCPP_INFO(get_logger(), "双臂目标关节值计算完成，共%zu个关节", dual_target_joint_values.size());
        
        // 检查关节限位
        if (!check_joint_limits(PLANNING_GROUP_DUAL, dual_target_joint_values)) {
            res->success = false;
            res->message = "双臂目标关节值超出硬件限位";
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }
        
        // 使用关节空间规划
        target_group->setJointValueTarget(dual_joint_list, dual_target_joint_values);
        plan_result = target_group->plan(plan);
        
        if (plan_result != moveit::core::MoveItErrorCode::SUCCESS) {
            res->success = false;
            res->message = "双臂轨迹规划失败: " + std::string(moveit::core::error_code_to_string(plan_result));
            RCLCPP_ERROR(get_logger(), res->message.c_str());
            return;
        }
        
        RCLCPP_INFO(get_logger(), "双臂轨迹规划成功");
    }

    // 检查规划结果
    if (plan_result != moveit::core::MoveItErrorCode::SUCCESS) {
        res->success = false;
        res->message = "轨迹规划失败: " + std::string(moveit::core::error_code_to_string(plan_result));
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    // 打印原始规划轨迹信息
    print_trajectory_info(get_logger(), "MoveIt原始规划轨迹（弧度）", plan.trajectory_.joint_trajectory);
    RCLCPP_INFO(get_logger(), "轨迹规划成功: 初始轨迹点数量=%zu", plan.trajectory_.joint_trajectory.points.size());

    // 5. 轨迹参数化（补全时间、速度、加速度）
    if (!smoothTrajectoryParameterization(plan, group_name)) {
        res->success = false;
        res->message = "轨迹参数化失败，无法补全时间/速度/加速度信息";
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    // 6. 轨迹优化（校准时间、终点速度归零等）
    auto optimized_rad_traj = optimize_trajectory_for_execution(plan.trajectory_.joint_trajectory);

    // 7. 转换为脉冲轨迹（下发到控制器）
    auto pulse_traj = rad_to_pulse(optimized_rad_traj);

    // 8. 执行轨迹
    bool exec_success = execute_optimized_trajectory(pulse_traj);
    if (!exec_success) {
        res->success = false;
        res->message = "轨迹执行失败";
        RCLCPP_ERROR(get_logger(), res->message.c_str());
        return;
    }

    // 9. 设置响应
    res->success = true;
    if (req->arm == "dual") {
        res->message = "双臂笛卡尔规划+执行成功";
    } else {
        res->message = req->arm + "臂笛卡尔规划+执行成功";
    }
    res->trajectory = optimized_rad_traj;

    // 计算轨迹总时长
    auto duration_to_sec = [](const builtin_interfaces::msg::Duration& dur) {
        return static_cast<double>(dur.sec) + static_cast<double>(dur.nanosec) / 1e9;
    };
    double total_duration = duration_to_sec(optimized_rad_traj.points.back().time_from_start);
    RCLCPP_INFO(get_logger(), "%s: 优化后轨迹点数量=%zu, 总时长=%.3fs",
                res->message.c_str(), optimized_rad_traj.points.size(), total_duration);
}



} // namespace art7by_arm_planning

// ==================== 主函数（不变）===================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    RCLCPP_INFO(rclcpp::get_logger("main"), "启动art7by_arm_planning节点");

    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);

    auto node = std::make_shared<art7by_arm_planning::PlanningInterfaceNode>(options);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    RCLCPP_INFO(rclcpp::get_logger("main"), "节点已关闭");
    return 0;
}
