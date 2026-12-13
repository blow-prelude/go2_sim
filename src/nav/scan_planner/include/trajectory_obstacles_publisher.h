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
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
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
    struct NodeConfig
    {
        // 坐标系与定位来源（运行期只读）
        std::string frame_id;
        std::string robot_frame;
        bool use_tf_pose{false};

        // 输入开关与话题（运行期只读）
        bool use_global_path{false};
        std::string global_path_topic;
        bool use_obstacle_cloud{false};
        std::string obstacle_cloud_topic;

        // 点云障碍物过滤（支持运行期动态修改）
        double obstacle_min_z{0.0};
        double obstacle_max_z{0.0};
        double obstacle_cloud_resolution{0.0};

        // 局部体素地图与双圆柱碰撞模型（支持运行期动态修改）
        double map_resolution{0.0};
        double map_x_size{0.0};
        double map_y_size{0.0};
        double map_z_size{0.0};
        double map_ground_height{0.0};
        double map_inflate_radius{0.0};
        double map_inflation_z_up{0.0};
        double map_inflation_z_down{0.0};
        double map_double_cylinder_offset{0.0};

        // 局部规划调度与动力学上限（支持运行期动态修改）
        double replan_period{0.0};
        double local_path_horizon{0.0};
        double max_vel{0.0};
        double max_acc{0.0};
        double ctrl_pt_dist{0.0};
        double feasibility_tolerance{0.0};

        // B 样条梯度优化权重与安全距离（支持运行期动态修改）
        double lambda_smooth{0.0};
        double lambda_collision{0.0};
        double lambda_feasibility{0.0};
        double lambda_fitness{0.0};
        double dist0{0.0};

        // 局部轨迹跟踪与速度指令输出
        bool publish_cmd_vel{false};
        std::string cmd_vel_topic;
        double cmd_vel_rate{0.0};
        double lookahead_distance{0.0};
        double goal_tolerance{0.0};
        double max_linear_vel{0.0};
        double max_angular_vel{0.0};
        double angular_gain{0.0};
        double heading_tolerance{0.0};
        double slow_down_distance{0.0};
    };

    template <typename T>
    T declare_required_parameter(const std::string &name, bool read_only);
    static std::string validate_config(const NodeConfig &cfg);
    static plan_env::GridMapConfig build_grid_map_config(const NodeConfig &cfg);
    static scan_planner::BsplineOptimizerConfig build_optimizer_config(const NodeConfig &cfg);
    static scan_planner::PlannerConfig build_planner_config(const NodeConfig &cfg);

    void load_parameters();
    void init_scan_planner_base();
    rcl_interfaces::msg::SetParametersResult on_parameters_set(
        const std::vector<rclcpp::Parameter> &parameters);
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

    NodeConfig config_{};
    bool use_tf_pose_active_ = false;
    bool pose_valid_ = false;
    std::size_t track_index_ = 0;
    bool goal_reached_ = true;
    rclcpp::Time last_plan_time_{0, 0, RCL_ROS_TIME};
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

#endif  // TRAJECTORY_OBSTACLES_PUBLISHER_H_
