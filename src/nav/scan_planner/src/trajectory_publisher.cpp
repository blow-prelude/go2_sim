/**
 * @file      trajectory_publisher.cpp
 * @brief     SCAN-Planner ROS 2 trajectory and obstacle visualization implementation.
 * @author    juchunyu <juchunyu@qq.com>
 * @date      2026-07-23 20:00:01
 * @copyright Copyright (c) 2025-2026 Institute of Robotics Planning and Control (IRPC).
 *            All rights reserved.
 * This source implements interactive path input, planning, and visualization behavior.
 */

#include "trajectory_obstacles_publisher.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include "geometry_msgs/msg/quaternion.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2/utils.h"

using scan_planner::ObstacleInfo;
using scan_planner::PathPoint;
using scan_planner::PlannerInterface;

TrajectoryAndObstaclesPublisher::TrajectoryAndObstaclesPublisher() 
    : Node("scan_planner_interactive_node"),
      has_valid_global_path_(false),
      has_obstacles_(false),
      should_plan_(true),
      needs_replan_(false)
{
    // 1. 读取参数（决定坐标系、输入源与规划规模）
    load_parameters();

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    // 2. 创建发布者（可视化用）
    global_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("visual_global_path", 10);
    // a_star_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("visual_astar_path", 10);
    a_star_path_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("trajectories", 10);
    local_traj_pub_ = this->create_publisher<nav_msgs::msg::Path>("visual_local_trajectory", 10);
    plan_pub_ = this->create_publisher<nav_msgs::msg::Path>("plan", 10);
    obs_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("visual_obstacles", 10);
    // obs_local_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("visual_local_obstacles", 10);

    inflated_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("inflated_cloud", qos);
    inflated_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("inflated_voxel_marker", qos);
    inflated_edge_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("inflated_voxel_edges", qos);

    if (!use_global_path_) {
        // 无外部全局规划器时，2D Goal Pose 作为手点障碍物输入
        goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose",
            10,
            std::bind(&TrajectoryAndObstaclesPublisher::goal_pose_callback, this, std::placeholders::_1)
        );
    }

    // 全局参考路径输入：pct_planner 的 /pct_path，或退回 RViz 逐点打点
    if (use_global_path_) {
        global_path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
            global_path_topic_,
            10,
            std::bind(&TrajectoryAndObstaclesPublisher::global_path_callback, this, std::placeholders::_1)
        );
    } else {
        rviz_point_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
            "/clicked_point",
            10,
            std::bind(&TrajectoryAndObstaclesPublisher::rviz_point_callback, this, std::placeholders::_1)
        );
    }

    // 障碍物输入方式2：使用2D Pose Estimate工具添加
    pose_estimate_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::pose_estimate_callback, this, std::placeholders::_1)
    );

    // 规划启停控制
    trigger_plan_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/trigger_plan",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::trigger_plan_callback, this, std::placeholders::_1)
    );

    // 3. 位姿来源：TF 优先，缺失时回落到 /initialpose 手动给定
    if (use_tf_pose_) {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

    // 4. 障碍物来源：SLAM 世界点云（与本项目 FASTLIO2 对接）
    if (use_obstacle_cloud_) {
        obstacle_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            obstacle_cloud_topic_,
            rclcpp::QoS(rclcpp::KeepLast(2)),
            std::bind(&TrajectoryAndObstaclesPublisher::obstacle_cloud_callback, this, std::placeholders::_1)
        );
    }

    // 5. 初始化SCAN-Planner基础配置
    init_scan_planner_base();

    last_plan_time_ = this->now();

    // 6. 定时器：5Hz触发规划与发布
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(200),
        std::bind(&TrajectoryAndObstaclesPublisher::publish_and_plan, this)
    );

    // 7. 速度指令输出：跟踪优化后的局部轨迹
    if (publish_cmd_vel_) {
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
        control_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / cmd_vel_rate_),
            std::bind(&TrajectoryAndObstaclesPublisher::control_loop, this)
        );
    }

    RCLCPP_INFO(this->get_logger(), "Interactive SCAN-Planner Node Ready!");
    RCLCPP_INFO(this->get_logger(), "=== 使用方法 ===");
    RCLCPP_INFO(this->get_logger(), "1. 全局参考路径：%s",
                use_global_path_ ? ("订阅 " + global_path_topic_).c_str()
                                 : "使用Publish Point工具在RViz中依次打点");
    RCLCPP_INFO(this->get_logger(), "2. 添加障碍物：%s",
                use_obstacle_cloud_ ? ("订阅点云 " + obstacle_cloud_topic_ + "（自动）").c_str()
                                    : "使用2D Pose Estimate工具在RViz中点击");
    RCLCPP_INFO(this->get_logger(), "3. 机器人位姿：%s",
                use_tf_pose_ ? ("TF " + frame_id_ + " -> " + robot_frame_).c_str()
                             : "使用2D Pose Estimate工具给定");
    RCLCPP_INFO(this->get_logger(), "4. 规划启停：ros2 topic pub /trigger_plan std_msgs/Bool \"{data: true}\"");
    RCLCPP_INFO(this->get_logger(), "5. 轨迹输出：/plan；速度指令：%s",
                publish_cmd_vel_ ? cmd_vel_topic_.c_str() : "未启用");
}

// 读取 ROS 参数并在边界处做合法性校验
void TrajectoryAndObstaclesPublisher::load_parameters()
{
    frame_id_ = declare_parameter<std::string>("frame_id", frame_id_);
    robot_frame_ = declare_parameter<std::string>("robot_frame", robot_frame_);
    use_tf_pose_ = declare_parameter<bool>("use_tf_pose", use_tf_pose_);

    use_obstacle_cloud_ = declare_parameter<bool>("use_obstacle_cloud", use_obstacle_cloud_);
    obstacle_cloud_topic_ = declare_parameter<std::string>("obstacle_cloud_topic", obstacle_cloud_topic_);
    obstacle_min_z_ = declare_parameter<double>("obstacle_min_z", obstacle_min_z_);
    obstacle_max_z_ = declare_parameter<double>("obstacle_max_z", obstacle_max_z_);
    obstacle_cloud_resolution_ =
        declare_parameter<double>("obstacle_cloud_resolution", obstacle_cloud_resolution_);

    max_vel_ = declare_parameter<double>("max_vel", max_vel_);
    max_acc_ = declare_parameter<double>("max_acc", max_acc_);
    max_jerk_ = declare_parameter<double>("max_jerk", max_jerk_);
    replan_period_ = declare_parameter<double>("replan_period", replan_period_);

    use_global_path_ = declare_parameter<bool>("use_global_path", use_global_path_);
    global_path_topic_ = declare_parameter<std::string>("global_path_topic", global_path_topic_);
    local_path_horizon_ = declare_parameter<double>("local_path_horizon", local_path_horizon_);

    publish_cmd_vel_ = declare_parameter<bool>("publish_cmd_vel", publish_cmd_vel_);
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", cmd_vel_topic_);
    cmd_vel_rate_ = declare_parameter<double>("cmd_vel_rate", cmd_vel_rate_);
    lookahead_distance_ = declare_parameter<double>("lookahead_distance", lookahead_distance_);
    goal_tolerance_ = declare_parameter<double>("goal_tolerance", goal_tolerance_);
    max_linear_vel_ = declare_parameter<double>("max_linear_vel", max_linear_vel_);
    max_angular_vel_ = declare_parameter<double>("max_angular_vel", max_angular_vel_);
    angular_gain_ = declare_parameter<double>("angular_gain", angular_gain_);
    heading_tolerance_ = declare_parameter<double>("heading_tolerance", heading_tolerance_);
    slow_down_distance_ = declare_parameter<double>("slow_down_distance", slow_down_distance_);

    map_resolution_ = declare_parameter<double>("map_resolution", map_resolution_);
    map_x_size_ = declare_parameter<double>("map_x_size", map_x_size_);
    map_y_size_ = declare_parameter<double>("map_y_size", map_y_size_);
    map_z_size_ = declare_parameter<double>("map_z_size", map_z_size_);
    map_inflate_value_ = declare_parameter<double>("map_inflate_radius", map_inflate_value_);

    if (obstacle_min_z_ >= obstacle_max_z_) {
        throw std::invalid_argument("obstacle_min_z must be smaller than obstacle_max_z");
    }
    if (obstacle_cloud_resolution_ <= 0.0) {
        throw std::invalid_argument("obstacle_cloud_resolution must be positive");
    }
    if (replan_period_ < 0.0) {
        throw std::invalid_argument("replan_period must not be negative");
    }
    if (map_resolution_ <= 0.0 || map_x_size_ <= 0.0 || map_y_size_ <= 0.0 ||
        map_z_size_ <= 0.0 || map_inflate_value_ < 0.0) {
        throw std::invalid_argument("map_resolution/map_*_size must be positive and "
                                    "map_inflate_radius non-negative");
    }
    if (max_vel_ <= 0.0 || max_acc_ <= 0.0 || max_jerk_ <= 0.0) {
        throw std::invalid_argument("max_vel/max_acc/max_jerk must be positive");
    }
    if (local_path_horizon_ < 0.0) {
        throw std::invalid_argument("local_path_horizon must not be negative");
    }
    if (cmd_vel_rate_ <= 0.0 || lookahead_distance_ <= 0.0 || goal_tolerance_ <= 0.0 ||
        max_linear_vel_ <= 0.0 || max_angular_vel_ <= 0.0 || angular_gain_ <= 0.0 ||
        heading_tolerance_ <= 0.0 || heading_tolerance_ >= M_PI || slow_down_distance_ < 0.0) {
        throw std::invalid_argument(
            "cmd_vel_rate/lookahead_distance/goal_tolerance/max_*/angular_gain must be positive "
            "and heading_tolerance within (0, pi)");
    }
}

// 初始化SCAN-Planner基础参数
void TrajectoryAndObstaclesPublisher::init_scan_planner_base()
{
    scan_planner_ = std::make_shared<PlannerInterface>();
    scan_planner_->initParam(max_vel_, max_acc_, max_jerk_);
    scan_planner_->initEsdfMap(
        map_x_size_, map_y_size_, map_z_size_,
        map_resolution_, map_origin_, map_inflate_value_
    );
}

// 从 TF 读取机器人在规划坐标系下的位姿
bool TrajectoryAndObstaclesPublisher::update_pose_from_tf()
{
    if (!tf_buffer_) {
        return false;
    }

    try {
        const geometry_msgs::msg::TransformStamped tf =
            tf_buffer_->lookupTransform(frame_id_, robot_frame_, tf2::TimePointZero);
        cur_pose_.x = static_cast<float>(tf.transform.translation.x);
        cur_pose_.y = static_cast<float>(tf.transform.translation.y);
        cur_pose_.z = 0.2f;
        cur_pose_.theta = static_cast<float>(tf2::getYaw(tf2::Quaternion(
            tf.transform.rotation.x, tf.transform.rotation.y,
            tf.transform.rotation.z, tf.transform.rotation.w)));
        pose_valid_ = true;
        return true;
    } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "TF %s -> %s 不可用：%s", frame_id_.c_str(), robot_frame_.c_str(), ex.what());
        return false;
    }
}

// 统一添加障碍物函数
void TrajectoryAndObstaclesPublisher::add_obstacle_at_position(double x, double y)
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    ObstacleInfo obs;
    obs.x = x;
    obs.y = y;
    
    obstacles_.push_back(obs);
    has_obstacles_ = true;
    needs_replan_ = true;

    RCLCPP_INFO(this->get_logger(), "添加障碍物: (%.2f, %.2f), 总障碍物数量: %zu", 
                x, y, obstacles_.size());
}

// SLAM 世界点云回调：过滤高度后投影为二维障碍物，作为规划输入
void TrajectoryAndObstaclesPublisher::obstacle_cloud_callback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    if (msg->width == 0 || msg->height == 0) {
        return;
    }

    bool has_x = false;
    bool has_y = false;
    bool has_z = false;
    for (const auto& field : msg->fields) {
        if (field.name == "x") {
            has_x = true;
        } else if (field.name == "y") {
            has_y = true;
        } else if (field.name == "z") {
            has_z = true;
        }
    }
    if (!has_x || !has_y || !has_z) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                              "障碍物点云缺少 x/y/z 字段，无法解析");
        return;
    }

    // 点云与本节点规划坐标系不一致时，先查询 TF 再逐点变换。
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();
    if (msg->header.frame_id != frame_id_) {
        if (!tf_buffer_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "点云坐标系 %s 与规划坐标系 %s 不一致，但 TF 位姿来源已关闭",
                                 msg->header.frame_id.c_str(), frame_id_.c_str());
            return;
        }
        try {
            const geometry_msgs::msg::TransformStamped tf =
                tf_buffer_->lookupTransform(frame_id_, msg->header.frame_id, tf2::TimePointZero);
            Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                                 tf.transform.rotation.y, tf.transform.rotation.z);
            rotation = q.normalized().toRotationMatrix();
            translation = Eigen::Vector3d(tf.transform.translation.x,
                                          tf.transform.translation.y,
                                          tf.transform.translation.z);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "点云坐标系 %s -> %s 变换不可用：%s",
                                 msg->header.frame_id.c_str(), frame_id_.c_str(), ex.what());
            return;
        }
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::set<std::pair<int, int>> visited_cells;
    std::vector<ObstacleInfo> cloud_obstacles;

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        Eigen::Vector3d point(static_cast<double>(*iter_x),
                              static_cast<double>(*iter_y),
                              static_cast<double>(*iter_z));
        if (!point.allFinite()) {
            continue;
        }
        point = rotation * point + translation;
        if (point.z() < obstacle_min_z_ || point.z() > obstacle_max_z_) {
            continue;
        }

        // 按分辨率做二维降采样，避免同一障碍物重复膨胀。
        const int ix = static_cast<int>(std::floor(point.x() / obstacle_cloud_resolution_));
        const int iy = static_cast<int>(std::floor(point.y() / obstacle_cloud_resolution_));
        if (!visited_cells.insert({ix, iy}).second) {
            continue;
        }

        ObstacleInfo obs;
        obs.x = static_cast<float>(point.x());
        obs.y = static_cast<float>(point.y());
        cloud_obstacles.push_back(obs);
    }

    obstacles_.swap(cloud_obstacles);
    has_obstacles_ = !obstacles_.empty();
    needs_replan_ = true;
}

// 2D Pose Estimate回调函数
void TrajectoryAndObstaclesPublisher::pose_estimate_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    // 1. 更新机器人初始位姿（手动给定时覆盖 TF 来源）
    use_tf_pose_ = false;
    cur_pose_.x = static_cast<float>(msg->pose.pose.position.x);
    cur_pose_.y = static_cast<float>(msg->pose.pose.position.y);
    cur_pose_.z = 0.2f;
    // 计算偏航角（使用tf2或手动计算，确保正确）
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    cur_pose_.theta = static_cast<float>(tf2::getYaw(q));
    pose_valid_ = true;

    // 2. 触发规划逻辑
    if (!global_plan_traj_.empty()) {
        needs_replan_ = true;
        RCLCPP_INFO(this->get_logger(), "初始位置更新，已切换为手动位姿并触发重新规划");
    } else {
        RCLCPP_WARN(this->get_logger(), "初始位置已更新，但无全局参考路径，无法规划！");
    }
}

// 触发规划话题回调
void TrajectoryAndObstaclesPublisher::trigger_plan_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    should_plan_ = msg->data;
    if (should_plan_) {
        needs_replan_ = true;
    }
    RCLCPP_INFO(this->get_logger(), "规划已%s", should_plan_ ? "启动" : "停止");
}

// 处理2D Nav Goal - 生成从起点到目标的直线路
void TrajectoryAndObstaclesPublisher::goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    add_obstacle_at_position(msg->pose.position.x, msg->pose.position.y);
}

// 生成直线路径
void TrajectoryAndObstaclesPublisher::generate_straight_path(const geometry_msgs::msg::PoseStamped& start, 
                                                           const geometry_msgs::msg::PoseStamped& goal)
{
    global_plan_traj_.clear();

    // 计算路径点数量（每0.1米一个点）
    double dx = goal.pose.position.x - start.pose.position.x;
    double dy = goal.pose.position.y - start.pose.position.y;
    double distance = std::sqrt(dx*dx + dy*dy);
    int num_points = std::max(2, static_cast<int>(distance / 0.1));

    // 生成直线路径点
    for (int i = 0; i < num_points; ++i) {
        double ratio = static_cast<double>(i) / (num_points - 1);
        PathPoint point;
        point.x = start.pose.position.x + ratio * dx;
        point.y = start.pose.position.y + ratio * dy;
        point.z = 0.2;
        global_plan_traj_.push_back(point);
    }
}

// // 处理Publish Point点击 - 添加障碍物
void TrajectoryAndObstaclesPublisher::rviz_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    // global_plan_traj_.clear();
    PathPoint point;
    point.x = msg->point.x;
    point.y = msg->point.y;
    point.z = 0; // 使用z作为theta角度
    global_plan_traj_.push_back(point);
    std::cout << "从RViz接收到全局路径点: (" << point.x << ", " << point.y << ")" << std::endl;
    final_goal_ = point;
    has_valid_global_path_ = true;
    needs_replan_ = true;
    goal_reached_ = false;
}

// 原有的全局路径回调
void TrajectoryAndObstaclesPublisher::rviz_global_path_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    if (msg->poses.empty())
    {
        RCLCPP_WARN(this->get_logger(), "从RViz接收到空的全局路径!");
        has_valid_global_path_ = false;
        return;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    global_plan_traj_.clear();
    for (const auto& pose_stamped : msg->poses)
    {
        PathPoint path_point;
        path_point.x = pose_stamped.pose.position.x;
        path_point.y = pose_stamped.pose.position.y;
        path_point.z = 0.2;//pose_stamped.pose.position.z;
        global_plan_traj_.push_back(path_point);
    }

    has_valid_global_path_ = true;
    needs_replan_ = true;
    
    RCLCPP_INFO(this->get_logger(), "从RViz接收到全局路径 (大小: %zu)", global_plan_traj_.size());
}

// 全局规划器（pct_planner）路径回调：替换参考路径并从头开始跟踪
void TrajectoryAndObstaclesPublisher::global_path_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    if (msg->poses.empty())
    {
        RCLCPP_WARN(this->get_logger(), "从 %s 接收到空的全局路径", global_path_topic_.c_str());
        return;
    }
    if (msg->header.frame_id != frame_id_)
    {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                              "全局路径坐标系 %s 与规划坐标系 %s 不一致，拒绝使用",
                              msg->header.frame_id.c_str(), frame_id_.c_str());
        return;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    global_plan_traj_.clear();
    for (const auto& pose_stamped : msg->poses)
    {
        PathPoint path_point{};
        path_point.x = static_cast<float>(pose_stamped.pose.position.x);
        path_point.y = static_cast<float>(pose_stamped.pose.position.y);
        path_point.z = 0.2f;
        global_plan_traj_.push_back(path_point);
    }

    final_goal_ = global_plan_traj_.back();
    has_valid_global_path_ = true;
    needs_replan_ = true;
    track_index_ = 0;
    goal_reached_ = false;

    RCLCPP_INFO(this->get_logger(), "收到全局路径 (大小: %zu)，终点 (%.2f, %.2f)",
                global_plan_traj_.size(), final_goal_.x, final_goal_.y);
}

// 核心逻辑：检查数据更新→触发规划→发布结果
void TrajectoryAndObstaclesPublisher::publish_and_plan()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (use_tf_pose_) {
        update_pose_from_tf();
    }

    // 输入变化后按 replan_period 限频重新规划
    if (needs_replan_ && should_plan_)
    {
        if (global_plan_traj_.empty())
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "尚无全局参考路径（等待 %s），或先用 Publish Point 打点",
                                 global_path_topic_.c_str());
        }
        else if ((this->now() - last_plan_time_).seconds() >= replan_period_)
        {
            a_star_pathes_.clear();
            std::vector<PathPoint> global_plan_traj_temp;

            discretize_trajectory(global_plan_traj_, global_plan_traj_temp, 0.2);

            float mindist = std::numeric_limits<float>::max();
            int minddex = 0;
            for (int i = 0; i < static_cast<int>(global_plan_traj_temp.size()); i++)
            {
                double dist = distance(global_plan_traj_temp[i], cur_pose_);
                if (dist < mindist)
                {
                    mindist = dist;
                    minddex = i;
                }
            }

            std::vector<PathPoint> global_plan_traj_after;
            global_plan_traj_after.push_back(cur_pose_);
            for (int i = minddex; i < static_cast<int>(global_plan_traj_temp.size()); i++)
            {
                global_plan_traj_after.push_back(global_plan_traj_temp[i]);
            }
            discretize_trajectory(global_plan_traj_after, global_plan_traj_temp, 0.2);

            if (global_plan_traj_temp.size() < 2)
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "全局参考路径点不足（至少需要 2 个），跳过规划");
                needs_replan_ = false;
                return;
            }

            // 局部规划只取当前位姿前方的一段参考路径，避免长距离全局路径撑爆优化规模。
            if (local_path_horizon_ > 0.0)
            {
                double arc_length = 0.0;
                std::size_t keep = global_plan_traj_temp.size();
                for (std::size_t i = 1; i < global_plan_traj_temp.size(); ++i)
                {
                    arc_length += distance(global_plan_traj_temp[i - 1], global_plan_traj_temp[i]);
                    if (arc_length >= local_path_horizon_)
                    {
                        keep = i + 1;
                        break;
                    }
                }
                global_plan_traj_temp.resize(keep);
            }

            scan_planner_->setPathPoint(global_plan_traj_temp);
            scan_planner_->setGridMapPos(cur_pose_);
            scan_planner_->setObstacles(obstacles_);

            // 触发SCAN-Planner规划
            scan_planner_->makePlan();

            scan_planner_->getAStarPath(a_star_pathes_);

            if (has_obstacles_) {
                RCLCPP_INFO(this->get_logger(), "规划完成! 包含障碍物避让. 路径点: %zu, 障碍物: %zu",
                            global_plan_traj_.size(), obstacles_.size());
            } else {
                RCLCPP_INFO(this->get_logger(), "规划完成! 无障碍物. 路径点: %zu",
                            global_plan_traj_.size());
            }

            // 规划完成后复位标志，等待下一次输入更新；新轨迹以当前位姿为起点，跟踪从头开始
            needs_replan_ = false;
            track_index_ = 0;
            last_plan_time_ = this->now();
        }
    }

    // 发布所有可视化数据（无论是否更新，保持实时显示）
    publish_global_path();
    publish_planned_trajectory();
    publish_obstacles();
    publish_a_star_path();
    publish_local_obstacles();
}


void TrajectoryAndObstaclesPublisher::makePointCloud2(
    const std::vector<Eigen::Vector3d>& points)
{
    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header.frame_id = frame_id_;
    cloud_msg.header.stamp = this->now();
    cloud_msg.height = 1;
    cloud_msg.width = static_cast<std::uint32_t>(points.size());
    cloud_msg.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");
    for (const auto& point : points) {
        *iter_x = static_cast<float>(point.x());
        *iter_y = static_cast<float>(point.y());
        *iter_z = static_cast<float>(point.z());
        ++iter_x;
        ++iter_y;
        ++iter_z;
    }

    inflated_cloud_pub_->publish(cloud_msg);
}

void TrajectoryAndObstaclesPublisher::makeInflatedVoxelMarker(
    const std::vector<Eigen::Vector3d>& points, double voxel_size)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id_;
  marker.header.stamp = this->now();
  marker.ns = "inflated_voxels";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 1.2 * voxel_size;
  marker.scale.y = 1.2 * voxel_size;
  marker.scale.z = 1.2 * voxel_size;
  marker.color.r = 1.0f;
  marker.color.g = 0.25f;
  marker.color.b = 0.02f;
  marker.color.a = 0.25f;
  marker.points.reserve(points.size());

  for (const auto& point : points) {
    geometry_msgs::msg::Point marker_point;
    marker_point.x = point.x();
    marker_point.y = point.y();
    marker_point.z = point.z();
    marker.points.push_back(marker_point);
  }

  inflated_marker_pub_->publish(marker);
}

void TrajectoryAndObstaclesPublisher::makeInflatedVoxelEdgeMarker(
    const std::vector<Eigen::Vector3d>& points, double voxel_size)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id_;
  marker.header.stamp = this->now();
  marker.ns = "inflated_voxel_edges";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.015;
  marker.color.r = 0.05f;
  marker.color.g = 0.05f;
  marker.color.b = 0.05f;
  marker.color.a = 1.0f;
  marker.points.reserve(points.size() * 24);

  const double half = 0.5 * voxel_size;
  const Eigen::Vector3d offsets[8] = {
      {-half, -half, -half}, {half, -half, -half}, {half, half, -half}, {-half, half, -half},
      {-half, -half, half},  {half, -half, half},  {half, half, half},  {-half, half, half},
  };
  const int edges[12][2] = {
      {0, 1}, {1, 2}, {2, 3}, {3, 0},
      {4, 5}, {5, 6}, {6, 7}, {7, 4},
      {0, 4}, {1, 5}, {2, 6}, {3, 7},
  };

  auto append_point = [&marker](const Eigen::Vector3d& point) {
      geometry_msgs::msg::Point marker_point;
      marker_point.x = point.x();
      marker_point.y = point.y();
      marker_point.z = point.z();
      marker.points.push_back(marker_point);
  };

  for (const auto& center : points) {
      for (const auto& edge : edges) {
      append_point(center + offsets[edge[0]]);
      append_point(center + offsets[edge[1]]);
      }
  }

  inflated_edge_marker_pub_->publish(marker);
}

// 发布可视化全局路径
void TrajectoryAndObstaclesPublisher::publish_global_path()
{
    // if (global_plan_traj_.empty()) return;

    nav_msgs::msg::Path visual_path;
    visual_path.header.stamp = this->now();
    visual_path.header.frame_id = frame_id_;

    for (const auto& path_point : global_plan_traj_)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = visual_path.header;
        pose.pose.position.x = path_point.x;
        pose.pose.position.y = path_point.y;
        pose.pose.position.z = path_point.z;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, 0.0);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();

        visual_path.poses.push_back(pose);
    }

    global_path_pub_->publish(visual_path);
}

void TrajectoryAndObstaclesPublisher::publish_a_star_path()
{
    // 如果没有路径数据，直接返回
    if (a_star_pathes_.empty())
    {
      // A* 只用于可视化搜索过程，优化成功也可能没有中间搜索结果，降为调试级别。
      RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                            "a_star_pathes_ 为空，暂无可发布的搜索轨迹");
      return;
    }

    // 创建一个MarkerArray消息
    visualization_msgs::msg::MarkerArray marker_array_msg;

    // 遍历 a_star_pathes_ 中的每一条路径
    for (size_t i = 0; i < a_star_pathes_.size(); ++i)
    {
      const std::vector<Eigen::Vector3d>& current_path = a_star_pathes_[i];

      // 1. 创建一个Marker对象
      visualization_msgs::msg::Marker marker;

      // 2. 设置Marker的基本信息
      marker.header.frame_id = frame_id_; // 非常重要！指定轨迹所在的坐标系
      marker.header.stamp = this->get_clock()->now();
      marker.ns = "a_star_paths"; // 命名空间，用于分组管理Marker
      marker.id = i;              // 每条路径必须有唯一的ID
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP; // 类型为线串
      marker.action = visualization_msgs::msg::Marker::ADD;      // 动作是添加

      // 3. 设置线的视觉属性
      marker.scale.x = 0.1; // 线宽为0.1米

      // 设置颜色（RGBA格式），每条路径可以设置不同的颜色
      marker.color.r = 1.0 - (i * 0.3); // 红色分量
      marker.color.g = 0.2;             // 绿色分量
      marker.color.b = 0.2 + (i * 0.3); // 蓝色分量
      marker.color.a = 1.0;             // 透明度（1.0为完全不透明）

      // 4. 填充路径点
      for (const auto& eigen_point : current_path)
      {
        geometry_msgs::msg::Point ros_point;
        ros_point.x = eigen_point.x();
        ros_point.y = eigen_point.y();
        ros_point.z = eigen_point.z(); // 2D轨迹，z轴设为0

        marker.points.push_back(ros_point);
      }

      // 5. 将当前路径的Marker添加到MarkerArray中
      marker_array_msg.markers.push_back(marker);
    }

    // 6. 发布MarkerArray消息
    a_star_path_pub_->publish(marker_array_msg);
    // RCLCPP_INFO(this->get_logger(), "a_star_path_pub_ Published %zu trajectories.", a_star_pathes_.size());

}

// 发布SCAN-Planner规划后的局部轨迹
void TrajectoryAndObstaclesPublisher::publish_planned_trajectory()
{
    planned_traj.clear();
    scan_planner_->getLocalPlanTrajResults(planned_traj);

    // if (planned_traj.empty()) return;

    nav_msgs::msg::Path visual_traj;
    visual_traj.header.stamp = this->now();
    visual_traj.header.frame_id = frame_id_;

    for (size_t i = 0; i < planned_traj.size(); ++i)
    {
        // std::cout << "[publish_planned_trajectory] x = " << planned_traj[i].x << " y =" << planned_traj[i].y << std::endl;
        geometry_msgs::msg::PoseStamped pose;
        pose.header = visual_traj.header;
        pose.pose.position.x = planned_traj[i].x;
        pose.pose.position.y = planned_traj[i].y;
        pose.pose.position.z = planned_traj[i].z;
        
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, 0.0);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();

        visual_traj.poses.push_back(pose);
    }

    local_traj_pub_->publish(visual_traj);

    // 同一条轨迹以标准路径话题输出，供后续控制器/跟踪模块使用
    nav_msgs::msg::Path plan_path = visual_traj;
    plan_pub_->publish(plan_path);
}

// 发布可视化障碍物
void TrajectoryAndObstaclesPublisher::publish_obstacles()
{
    // if (obstacles_.empty()) return;

    sensor_msgs::msg::PointCloud2 visual_obs;
    visual_obs.header.stamp = this->now();
    visual_obs.header.frame_id = frame_id_;
    visual_obs.width = obstacles_.size();
    visual_obs.height = 1;
    visual_obs.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(visual_obs);
    modifier.setPointCloud2FieldsByString(1, "xyz");

    sensor_msgs::PointCloud2Iterator<float> iter_x(visual_obs, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(visual_obs, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(visual_obs, "z");

    for (const auto& obs : obstacles_)
    {
        *iter_x = static_cast<float>(obs.x);
        *iter_y = static_cast<float>(obs.y);
        *iter_z = 0.0f;
        ++iter_x;
        ++iter_y;
        ++iter_z;
    }

    obs_pub_->publish(visual_obs);
}

void TrajectoryAndObstaclesPublisher::publish_local_obstacles()
{
    std::vector<Eigen::Vector3d> obstacles;
    scan_planner_->getObstacles(obstacles);

    makePointCloud2(obstacles);

    makeInflatedVoxelMarker(obstacles, map_resolution_);

    makeInflatedVoxelEdgeMarker(obstacles, map_resolution_);
}

// 角度归一化到 [-pi, pi]
double TrajectoryAndObstaclesPublisher::normalize_angle(double angle)
{
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

void TrajectoryAndObstaclesPublisher::publish_velocity(double linear, double angular)
{
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = linear;
    cmd.linear.y = 0.0;
    cmd.linear.z = 0.0;
    cmd.angular.x = 0.0;
    cmd.angular.y = 0.0;
    cmd.angular.z = angular;
    cmd_vel_pub_->publish(cmd);
}

// 局部轨迹跟踪：最近点 + 前视点纯追踪，输出到 cmd_vel
void TrajectoryAndObstaclesPublisher::control_loop()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    // 位姿、轨迹任一不可用时不发速度，避免机器人盲走。
    if (!pose_valid_ || planned_traj.size() < 2 || goal_reached_)
    {
        publish_velocity(0.0, 0.0);
        return;
    }

    const double goal_distance = distance(cur_pose_, final_goal_);
    if (goal_distance < goal_tolerance_)
    {
        goal_reached_ = true;
        publish_velocity(0.0, 0.0);
        RCLCPP_INFO(this->get_logger(), "已到达目标点 (%.2f, %.2f)",
                    final_goal_.x, final_goal_.y);
        return;
    }

    if (track_index_ >= planned_traj.size())
    {
        track_index_ = planned_traj.size() - 1;
    }

    // 从上次的跟踪位置向前搜索最近点，避免轨迹自交时来回跳变。
    std::size_t nearest = track_index_;
    double nearest_distance = std::numeric_limits<double>::max();
    for (std::size_t i = track_index_; i < planned_traj.size(); ++i)
    {
        const double candidate = distance(planned_traj[i], cur_pose_);
        if (candidate < nearest_distance)
        {
            nearest_distance = candidate;
            nearest = i;
        }
    }
    track_index_ = nearest;

    // 局部轨迹已走到末端但尚未到达全局终点：请求下一段局部规划。
    if (nearest + 1 >= planned_traj.size())
    {
        publish_velocity(0.0, 0.0);
        needs_replan_ = true;
        return;
    }

    // 沿轨迹累计弧长取前视点
    std::size_t lookahead = nearest;
    double arc_length = 0.0;
    for (std::size_t i = nearest; i + 1 < planned_traj.size(); ++i)
    {
        arc_length += distance(planned_traj[i], planned_traj[i + 1]);
        lookahead = i + 1;
        if (arc_length >= lookahead_distance_)
        {
            break;
        }
    }

    const PathPoint& target = planned_traj[lookahead];
    const double target_yaw = std::atan2(target.y - cur_pose_.y, target.x - cur_pose_.x);
    const double yaw_error = normalize_angle(target_yaw - cur_pose_.theta);

    const double angular = std::clamp(angular_gain_ * yaw_error, -max_angular_vel_, max_angular_vel_);

    // 朝向偏差过大时原地转向，接近终点时减速。
    double linear = 0.0;
    if (std::fabs(yaw_error) < heading_tolerance_)
    {
        linear = max_linear_vel_ * (1.0 - 0.5 * std::fabs(yaw_error) / heading_tolerance_);
        if (slow_down_distance_ > 0.0 && goal_distance < slow_down_distance_)
        {
            linear *= std::max(0.2, goal_distance / slow_down_distance_);
        }
    }

    publish_velocity(linear, angular);
}

// 计算两点之间的欧氏距离（单位：米）
double TrajectoryAndObstaclesPublisher::distance(const PathPoint& p1, const PathPoint& p2) {
    double dx = p2.x - p1.x;
    double dy = p2.y - p1.y;
    return std::sqrt(dx*dx + dy*dy);
}

/**
 * 将轨迹离散为均匀间隔的点（间隔10cm）
 * @param original_trajectory 原始轨迹（由多个顶点组成的折线）
 * @param discrete_trajectory 输出的离散轨迹
 * @param interval 间隔距离（单位：米，默认0.1米即10cm）
 */
void TrajectoryAndObstaclesPublisher::discretize_trajectory(const std::vector<PathPoint>& original_trajectory,
                                                            std::vector<PathPoint>& discrete_trajectory,
                                                            double interval) {
    if (original_trajectory.size() < 2) {
        // 调用方负责校验点数不足的情况并给出告警。
        return;
    }

    discrete_trajectory.clear();
    // 添加轨迹起点
    // discrete_trajectory.push_back(cur_pose_);
    discrete_trajectory.push_back(original_trajectory[0]);

    // 遍历原始轨迹的每一段线段
    for (size_t i = 0; i < original_trajectory.size() - 1; ++i) {
        const PathPoint& start = original_trajectory[i];
        const PathPoint& end = original_trajectory[i+1];
        const double seg_length = distance(start, end);  // 线段总长度

        if (seg_length < 1e-6) {  // 跳过长度接近0的线段（避免除零）
            continue;
        }

        // 每段至少输出终点，避免全局路径点间距小于 interval 时整段被丢掉。
        const int steps = std::max(1, static_cast<int>(std::ceil(seg_length / interval)));
        for (int j = 1; j <= steps; ++j) {
            const double ratio = static_cast<double>(j) / steps;
            PathPoint p{};
            p.x = start.x + ratio * (end.x - start.x);
            p.y = start.y + ratio * (end.y - start.y);
            p.z = start.z + ratio * (end.z - start.z);
            discrete_trajectory.push_back(p);
        }
    }
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TrajectoryAndObstaclesPublisher>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
