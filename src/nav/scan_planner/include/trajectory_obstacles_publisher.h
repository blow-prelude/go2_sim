/**
 * @file      trajectory_obstacles_publisher.h
 * @brief     SCAN-Planner ROS 2 trajectory and obstacle visualization node.
 * @author    juchunyu <juchunyu@qq.com>
 * @date      2026-07-23 20:00:01
 * @copyright Copyright (c) 2025-2026 Institute of Robotics Planning and Control (IRPC).
 *            All rights reserved.
 * This header declares interactive path input, planning, and visualization interfaces.
 */

#ifndef TRAJECTORY_OBSTACLES_PUBLISHER_H_
#define TRAJECTORY_OBSTACLES_PUBLISHER_H_

#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "planner_interface.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

class TrajectoryAndObstaclesPublisher : public rclcpp::Node
{
public:
    TrajectoryAndObstaclesPublisher();
    ~TrajectoryAndObstaclesPublisher() = default;

private:
    void load_parameters();
    void init_scan_planner_base();
    void publish_and_plan();

    // 回调函数
    void rviz_global_path_callback(const nav_msgs::msg::Path::SharedPtr msg);
    void goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void rviz_obstacles_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void rviz_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
    void pose_estimate_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
    void trigger_plan_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void obstacle_cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void global_path_callback(const nav_msgs::msg::Path::SharedPtr msg);

    // 局部轨迹跟踪：把优化后的轨迹转换成速度指令
    void control_loop();
    void publish_velocity(double linear, double angular);
    static double normalize_angle(double angle);

    // 发布函数
    void publish_global_path();
    void publish_planned_trajectory();
    void publish_obstacles();
    void publish_a_star_path();
    void publish_local_obstacles();

    // 辅助函数
    void generate_straight_path(const geometry_msgs::msg::PoseStamped& start,
                                const geometry_msgs::msg::PoseStamped& goal);
    void add_obstacle_at_position(double x, double y);
    bool update_pose_from_tf();

    void discretize_trajectory(
        const std::vector<scan_planner::PathPoint>& original_trajectory,
        std::vector<scan_planner::PathPoint>& discrete_trajectory,
        double interval = 0.1);

    double distance(const scan_planner::PathPoint& p1,
                    const scan_planner::PathPoint& p2);

    void makeInflatedVoxelMarker(const std::vector<Eigen::Vector3d>& points,
                                 double voxel_size);
    void makePointCloud2(const std::vector<Eigen::Vector3d>& points);
    void makeInflatedVoxelEdgeMarker(const std::vector<Eigen::Vector3d>& points,
                                     double voxel_size);

    // ROS 2 发布者/订阅者
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr a_star_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_traj_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obs_pub_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr inflated_cloud_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr inflated_marker_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr inflated_edge_marker_pub_;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr rviz_global_path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr rviz_obstacles_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_cloud_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr rviz_point_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_estimate_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr trigger_plan_sub_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    // TF 位姿来源
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // SCAN-Planner核心对象
    std::shared_ptr<scan_planner::PlannerInterface> scan_planner_;

    // 数据存储
    std::vector<scan_planner::PathPoint> global_plan_traj_;
    std::vector<scan_planner::ObstacleInfo> obstacles_;
    std::mutex data_mutex_;
    bool has_valid_global_path_;
    bool has_obstacles_;
    bool should_plan_;
    bool needs_replan_;
    bool flag_ = false;
    std::vector<scan_planner::PathPoint> planned_traj;
    scan_planner::PathPoint final_goal_{};

    scan_planner::PathPoint cur_pose_{};

    std::vector<std::vector<Eigen::Vector3d>> a_star_pathes_;

    // 坐标系参数
    std::string frame_id_ = "map";
    std::string robot_frame_ = "body";
    bool use_tf_pose_ = true;
    bool pose_valid_ = false;

    // 全局参考路径（来自 pct_planner 等全局规划器）
    bool use_global_path_ = false;
    std::string global_path_topic_ = "/pct_path";
    double local_path_horizon_ = 10.0;

    // 局部轨迹跟踪与速度指令
    bool publish_cmd_vel_ = false;
    std::string cmd_vel_topic_ = "/cmd_vel";
    double cmd_vel_rate_ = 20.0;
    double lookahead_distance_ = 0.6;
    double goal_tolerance_ = 0.35;
    double max_linear_vel_ = 0.6;
    double max_angular_vel_ = 1.0;
    double angular_gain_ = 1.5;
    double heading_tolerance_ = 0.8;
    double slow_down_distance_ = 1.0;
    std::size_t track_index_ = 0;
    bool goal_reached_ = true;

    // 障碍物点云参数
    bool use_obstacle_cloud_ = true;
    std::string obstacle_cloud_topic_ = "/fastlio2/world_cloud";
    double obstacle_min_z_ = 0.25;
    double obstacle_max_z_ = 1.2;
    double obstacle_cloud_resolution_ = 0.1;

    // 规划参数
    double max_vel_ = 2.0;
    double max_acc_ = 3.0;
    double max_jerk_ = 4.0;
    double replan_period_ = 1.0;
    rclcpp::Time last_plan_time_{0, 0, RCL_ROS_TIME};

    double map_resolution_ = 0.1;
    double map_x_size_ = 50.0;
    double map_y_size_ = 50.0;
    double map_z_size_ = 5.0;
    Eigen::Vector3d map_origin_ = Eigen::Vector3d(0.0, 0.0, 0.0);
    double map_inflate_value_ = 0.5;

    double theta_ = 0.0;
};

#endif  // TRAJECTORY_OBSTACLES_PUBLISHER_H_
