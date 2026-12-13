#include <queue>
#include <mutex>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "localizers/commons.h"
#include "localizers/icp_localizer.h"
#include "interface/srv/relocalize.hpp"
#include "interface/srv/is_valid.hpp"
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;

constexpr double kRadToDeg = 57.29577951308232;

template <typename T>
T yamlValue(const YAML::Node &config, const std::string &key, const T &fallback)
{
    const YAML::Node value = config[key];
    return value ? value.as<T>() : fallback;
}

struct NodeConfig
{
    std::string cloud_topic = "/fastlio2/body_cloud";
    std::string odom_topic = "/fastlio2/lio_odom";
    std::string map_frame = "map";
    std::string local_frame = "lidar";
    double update_hz = 1.0;
    double track_max_delta_trans = 0.30;
    double track_max_delta_deg = 10.0;
    int max_align_failures = 5;
    double recovery_score_thresh = 0.03;
    int recovery_confirm_count = 2;
};

struct NodeState
{
    std::mutex message_mutex;

    bool message_received = false;
    bool service_received = false;
    bool localize_success = false;
    bool recovery_search = false;
    bool has_align_time = false;
    int align_failures = 0;
    int recovery_hits = 0;
    rclcpp::Time last_align_time;
    builtin_interfaces::msg::Time last_message_time;
    CloudType::Ptr last_cloud = std::make_shared<CloudType>();
    M3D last_r = M3D::Identity();            // localmap_body_r
    V3D last_t = V3D::Zero();                // localmap_body_t
    M3D last_offset_r = M3D::Identity();     // map_localmap_r
    V3D last_offset_t = V3D::Zero();         // map_localmap_t
    M3D recovery_cand_r = M3D::Identity();
    V3D recovery_cand_t = V3D::Zero();
    M4F initial_guess = M4F::Identity();
};

class LocalizerNode : public rclcpp::Node
{
public:
    LocalizerNode() : Node("localizer_node")
    {
        RCLCPP_INFO(this->get_logger(), "Localizer Node Started");
        loadParameters();
        m_state.last_align_time = this->get_clock()->now();
        rclcpp::QoS qos = rclcpp::QoS(10);
        m_cloud_sub.subscribe(this, m_config.cloud_topic, qos.get_rmw_qos_profile());
        m_odom_sub.subscribe(this, m_config.odom_topic, qos.get_rmw_qos_profile());

        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        m_sync = std::make_shared<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>(message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>(10), m_cloud_sub, m_odom_sub);
        m_sync->setAgePenalty(0.1);
        m_sync->registerCallback(std::bind(&LocalizerNode::syncCB, this, std::placeholders::_1, std::placeholders::_2));
        m_localizer = std::make_shared<ICPLocalizer>(m_localizer_config);

        m_reloc_srv = this->create_service<interface::srv::Relocalize>("relocalize", std::bind(&LocalizerNode::relocCB, this, std::placeholders::_1, std::placeholders::_2));

        m_reloc_check_srv = this->create_service<interface::srv::IsValid>("relocalize_check", std::bind(&LocalizerNode::relocCheckCB, this, std::placeholders::_1, std::placeholders::_2));

        m_map_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_cloud", 10);

        m_timer = this->create_wall_timer(10ms, std::bind(&LocalizerNode::timerCB, this));
    }

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);
        if (config_path.empty())
            throw std::invalid_argument("config_path must not be empty");
        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
            throw std::invalid_argument("cannot load localizer config: " + config_path);
        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());

        m_config.cloud_topic = yamlValue(config, "cloud_topic", m_config.cloud_topic);
        m_config.odom_topic = yamlValue(config, "odom_topic", m_config.odom_topic);
        m_config.map_frame = yamlValue(config, "map_frame", m_config.map_frame);
        m_config.local_frame = yamlValue(config, "local_frame", m_config.local_frame);
        m_config.update_hz = yamlValue(config, "update_hz", m_config.update_hz);
        m_config.track_max_delta_trans = yamlValue(config, "track_max_delta_trans", m_config.track_max_delta_trans);
        m_config.track_max_delta_deg = yamlValue(config, "track_max_delta_deg", m_config.track_max_delta_deg);
        m_config.max_align_failures = yamlValue(config, "max_align_failures", m_config.max_align_failures);
        m_config.recovery_score_thresh = yamlValue(config, "recovery_score_thresh", m_config.recovery_score_thresh);
        m_config.recovery_confirm_count = yamlValue(config, "recovery_confirm_count", m_config.recovery_confirm_count);

        m_localizer_config.rough_scan_resolution = yamlValue(config, "rough_scan_resolution", m_localizer_config.rough_scan_resolution);
        m_localizer_config.rough_map_resolution = yamlValue(config, "rough_map_resolution", m_localizer_config.rough_map_resolution);
        m_localizer_config.rough_max_iteration = yamlValue(config, "rough_max_iteration", m_localizer_config.rough_max_iteration);
        m_localizer_config.rough_score_thresh = yamlValue(config, "rough_score_thresh", m_localizer_config.rough_score_thresh);
        m_localizer_config.rough_max_correspondence_distance = yamlValue(
            config, "rough_max_correspondence_distance", m_localizer_config.rough_max_correspondence_distance);

        m_localizer_config.refine_scan_resolution = yamlValue(config, "refine_scan_resolution", m_localizer_config.refine_scan_resolution);
        m_localizer_config.refine_map_resolution = yamlValue(config, "refine_map_resolution", m_localizer_config.refine_map_resolution);
        m_localizer_config.refine_max_iteration = yamlValue(config, "refine_max_iteration", m_localizer_config.refine_max_iteration);
        m_localizer_config.refine_score_thresh = yamlValue(config, "refine_score_thresh", m_localizer_config.refine_score_thresh);
        m_localizer_config.refine_max_correspondence_distance = yamlValue(
            config, "refine_max_correspondence_distance", m_localizer_config.refine_max_correspondence_distance);

        m_localizer_config.init_probe_xy_m = yamlValue(config, "init_probe_xy_m", m_localizer_config.init_probe_xy_m);
        m_localizer_config.init_probe_yaw_deg = yamlValue(config, "init_probe_yaw_deg", m_localizer_config.init_probe_yaw_deg);
        m_localizer_config.init_ambiguity_score_delta = yamlValue(config, "init_ambiguity_score_delta", m_localizer_config.init_ambiguity_score_delta);

        if (m_config.update_hz <= 0 || m_config.track_max_delta_trans <= 0 ||
            m_config.track_max_delta_deg <= 0 || m_config.max_align_failures <= 0 ||
            m_config.recovery_score_thresh <= 0 || m_config.recovery_confirm_count <= 0 ||
            m_localizer_config.rough_max_iteration <= 0 || m_localizer_config.refine_max_iteration <= 0 ||
            m_localizer_config.rough_max_correspondence_distance <= 0 ||
            m_localizer_config.refine_max_correspondence_distance <= 0 ||
            m_localizer_config.init_probe_xy_m <= 0 || m_localizer_config.init_probe_yaw_deg <= 0 ||
            m_localizer_config.init_ambiguity_score_delta <= 0)
            throw std::invalid_argument("localizer config has non-positive update or limit parameters");
    }
    void timerCB()
    {
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            if (!m_state.message_received)
                return;
        }

        const rclcpp::Time now = this->get_clock()->now();
        if (m_state.has_align_time)
        {
            if (now < m_state.last_align_time)
            {
                m_state.last_align_time = now;
            }
            else if ((now - m_state.last_align_time).seconds() < 1.0 / m_config.update_hz)
            {
                builtin_interfaces::msg::Time stamp;
                {
                    std::lock_guard<std::mutex> lock(m_state.message_mutex);
                    stamp = m_state.last_message_time;
                }
                sendBroadCastTF(stamp);
                return;
            }
        }
        m_state.last_align_time = now;
        m_state.has_align_time = true;

        M4F initial_guess = M4F::Identity();
        bool service_received = false;
        bool localized_before = false;
        bool recovery_search = false;
        M3D current_local_r;
        V3D current_local_t;
        M3D pred_body_r = M3D::Identity();
        V3D pred_body_t = V3D::Zero();
        builtin_interfaces::msg::Time current_time;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            service_received = m_state.service_received;
            localized_before = m_state.localize_success;
            recovery_search = m_state.recovery_search;
            pred_body_r = m_state.last_offset_r * m_state.last_r;
            pred_body_t = m_state.last_offset_r * m_state.last_t + m_state.last_offset_t;
            if (service_received)
                initial_guess = m_state.initial_guess;
            else
            {
                initial_guess.block<3, 3>(0, 0) = pred_body_r.cast<float>();
                initial_guess.block<3, 1>(0, 3) = pred_body_t.cast<float>();
            }
            current_local_r = m_state.last_r;
            current_local_t = m_state.last_t;
            current_time = m_state.last_message_time;
            m_localizer->setInput(m_state.last_cloud);
        }

        const bool result = m_localizer->align(
            initial_guess, service_received || recovery_search, service_received);
        const AlignDiagnostics &diag = m_localizer->diagnostics();
        if (!result)
        {
            int failures = 0;
            {
                std::lock_guard<std::mutex> lock(m_state.message_mutex);
                m_state.recovery_hits = 0;
                failures = ++m_state.align_failures;
            }
            RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 1000,
                "[reloc] event=align_fail stage=%s reason=%s score=%.6f thresh=%.3f count=%d limit=%d",
                diag.stage.c_str(), diag.reason.c_str(), diag.score, diag.thresh,
                failures, m_config.max_align_failures);
            if (failures >= m_config.max_align_failures)
            {
                RCLCPP_ERROR(this->get_logger(), "[reloc] event=fail_limit count=%d limit=%d",
                             failures, m_config.max_align_failures);
                std::lock_guard<std::mutex> lock(m_state.message_mutex);
                if (m_state.service_received)
                    m_state.service_received = false;
                else if (m_state.localize_success)
                    m_state.recovery_search = true;
                m_state.align_failures = 0;
            }
        }
        else
        {
            const M3D map_body_r = initial_guess.block<3, 3>(0, 0).cast<double>();
            const V3D map_body_t = initial_guess.block<3, 1>(0, 3).cast<double>();
            const M3D next_r = map_body_r * current_local_r.transpose();
            const V3D next_t = -next_r * current_local_t + map_body_t;
            const double dt = (map_body_t - pred_body_t).norm();
            const double drot_deg = Eigen::AngleAxisd(pred_body_r.transpose() * map_body_r).angle() * kRadToDeg;

            // The initial fix legitimately jumps from identity to the map pose.
            if (!localized_before || service_received ||
                (dt <= m_config.track_max_delta_trans && drot_deg <= m_config.track_max_delta_deg))
            {
                {
                    std::lock_guard<std::mutex> lock(m_state.message_mutex);
                    m_state.last_offset_r = next_r;
                    m_state.last_offset_t = next_t;
                    m_state.align_failures = 0;
                    m_state.recovery_hits = 0;
                    m_state.recovery_search = false;
                    m_state.localize_success = true;
                    m_state.service_received = false;
                }
                RCLCPP_INFO(this->get_logger(),
                    "[reloc] event=align_ok dt=%.3f drot=%.2f rough=%.6f refine=%.6f off_t=%.3f,%.3f,%.3f",
                    dt, drot_deg, diag.rough_score, diag.refine_score, next_t.x(), next_t.y(), next_t.z());
            }
            else if (diag.refine_score <= m_config.recovery_score_thresh)
            {
                bool recovered = false;
                bool hit_fail_limit = false;
                int hits = 0;
                int failures = 0;
                {
                    std::lock_guard<std::mutex> lock(m_state.message_mutex);
                    if (m_state.recovery_hits > 0)
                    {
                        const M3D cand_body_r = m_state.recovery_cand_r * current_local_r;
                        const V3D cand_body_t = m_state.recovery_cand_r * current_local_t + m_state.recovery_cand_t;
                        const double cand_dt = (map_body_t - cand_body_t).norm();
                        const double cand_drot_deg =
                            Eigen::AngleAxisd(cand_body_r.transpose() * map_body_r).angle() * kRadToDeg;
                        if (cand_dt <= m_config.track_max_delta_trans &&
                            cand_drot_deg <= m_config.track_max_delta_deg)
                            ++m_state.recovery_hits;
                        else
                            m_state.recovery_hits = 1;
                    }
                    else
                    {
                        m_state.recovery_hits = 1;
                    }
                    m_state.recovery_cand_r = next_r;
                    m_state.recovery_cand_t = next_t;
                    hits = m_state.recovery_hits;

                    if (hits >= m_config.recovery_confirm_count)
                    {
                        m_state.last_offset_r = next_r;
                        m_state.last_offset_t = next_t;
                        m_state.align_failures = 0;
                        m_state.recovery_hits = 0;
                        m_state.recovery_search = false;
                        m_state.localize_success = true;
                        recovered = true;
                    }
                    else
                    {
                        failures = ++m_state.align_failures;
                        if (failures >= m_config.max_align_failures)
                        {
                            m_state.recovery_search = true;
                            m_state.align_failures = 0;
                            hit_fail_limit = true;
                        }
                    }
                }
                if (recovered)
                {
                    RCLCPP_INFO(this->get_logger(),
                        "[reloc] event=recover_ok dt=%.3f drot=%.2f hits=%d rough=%.6f refine=%.6f off_t=%.3f,%.3f,%.3f",
                        dt, drot_deg, hits, diag.rough_score, diag.refine_score,
                        next_t.x(), next_t.y(), next_t.z());
                }
                else
                {
                    RCLCPP_WARN(this->get_logger(),
                        "[reloc] event=offset_rejected dt=%.3f drot=%.2f limit_t=%.3f limit_deg=%.2f rough=%.6f refine=%.6f recovery_hits=%d/%d",
                        dt, drot_deg, m_config.track_max_delta_trans, m_config.track_max_delta_deg,
                        diag.rough_score, diag.refine_score, hits, m_config.recovery_confirm_count);
                    if (hit_fail_limit)
                        RCLCPP_ERROR(this->get_logger(), "[reloc] event=fail_limit count=%d limit=%d",
                                     failures, m_config.max_align_failures);
                }
            }
            else
            {
                bool hit_fail_limit = false;
                int failures = 0;
                {
                    std::lock_guard<std::mutex> lock(m_state.message_mutex);
                    m_state.recovery_hits = 0;
                    failures = ++m_state.align_failures;
                    if (failures >= m_config.max_align_failures)
                    {
                        m_state.recovery_search = true;
                        m_state.align_failures = 0;
                        hit_fail_limit = true;
                    }
                }
                RCLCPP_WARN(this->get_logger(),
                    "[reloc] event=offset_rejected dt=%.3f drot=%.2f limit_t=%.3f limit_deg=%.2f rough=%.6f refine=%.6f recovery_hits=0/%d",
                    dt, drot_deg, m_config.track_max_delta_trans, m_config.track_max_delta_deg,
                    diag.rough_score, diag.refine_score, m_config.recovery_confirm_count);
                if (hit_fail_limit)
                    RCLCPP_ERROR(this->get_logger(), "[reloc] event=fail_limit count=%d limit=%d",
                                 failures, m_config.max_align_failures);
            }
        }
        sendBroadCastTF(current_time);
        publishMapCloud(current_time);
    }
    void syncCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {

        std::lock_guard<std::mutex> lock(m_state.message_mutex);

        pcl::fromROSMsg(*cloud_msg, *m_state.last_cloud);

        m_state.last_r = Eigen::Quaterniond(odom_msg->pose.pose.orientation.w,
                                            odom_msg->pose.pose.orientation.x,
                                            odom_msg->pose.pose.orientation.y,
                                            odom_msg->pose.pose.orientation.z)
                             .toRotationMatrix();
        m_state.last_t = V3D(odom_msg->pose.pose.position.x,
                             odom_msg->pose.pose.position.y,
                             odom_msg->pose.pose.position.z);
        m_state.last_message_time = cloud_msg->header.stamp;
        if (!m_state.message_received)
        {
            m_state.message_received = true;
            m_config.local_frame = odom_msg->header.frame_id;
        }
    }

    void sendBroadCastTF(const builtin_interfaces::msg::Time &time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            transformStamped.header.frame_id = m_config.map_frame;
            transformStamped.child_frame_id = m_config.local_frame;
            transformStamped.header.stamp = time;
            Eigen::Quaterniond q(m_state.last_offset_r);
            V3D t = m_state.last_offset_t;
            transformStamped.transform.translation.x = t.x();
            transformStamped.transform.translation.y = t.y();
            transformStamped.transform.translation.z = t.z();
            transformStamped.transform.rotation.x = q.x();
            transformStamped.transform.rotation.y = q.y();
            transformStamped.transform.rotation.z = q.z();
            transformStamped.transform.rotation.w = q.w();
        }
        m_tf_broadcaster->sendTransform(transformStamped);
    }

    void relocCB(const std::shared_ptr<interface::srv::Relocalize::Request> request, std::shared_ptr<interface::srv::Relocalize::Response> response)
    {
        std::string pcd_path = request->pcd_path;
        float x = request->x;
        float y = request->y;
        float z = request->z;
        float yaw = request->yaw;
        float roll = request->roll;
        float pitch = request->pitch;
        RCLCPP_INFO(this->get_logger(),
            "[reloc] event=service pcd=%s x=%.3f y=%.3f z=%.3f yaw=%.4f pitch=%.4f roll=%.4f",
            pcd_path.c_str(), x, y, z, yaw, pitch, roll);

        if (!std::filesystem::exists(pcd_path))
        {
            response->success = false;
            response->message = "pcd file not found";
            RCLCPP_ERROR(this->get_logger(), "[reloc] event=map_failed reason=pcd_not_found path=%s", pcd_path.c_str());
            return;
        }

        Eigen::AngleAxisd yaw_angle = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
        Eigen::AngleAxisd roll_angle = Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd pitch_angle = Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY());
        bool load_flag = m_localizer->loadMap(pcd_path);
        if (!load_flag)
        {
            response->success = false;
            response->message = "load map failed";
            RCLCPP_ERROR(this->get_logger(), "[reloc] event=map_failed reason=load_failed path=%s", pcd_path.c_str());
            return;
        }
        RCLCPP_INFO(this->get_logger(), "[reloc] event=map_loaded points=%zu rough=%zu refine=%zu",
                    m_localizer->mapPoints(), m_localizer->roughMap()->size(), m_localizer->refineMap()->size());
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            m_state.initial_guess.setIdentity();
            m_state.initial_guess.block<3, 3>(0, 0) = (yaw_angle * roll_angle * pitch_angle).toRotationMatrix().cast<float>();
            m_state.initial_guess.block<3, 1>(0, 3) = V3F(x, y, z);
            m_state.service_received = true;
            m_state.localize_success = false;
            m_state.recovery_search = false;
            m_state.align_failures = 0;
            m_state.recovery_hits = 0;
        }

        response->success = true;
        response->message = "relocalize success";
        return;
    }

    void relocCheckCB(const std::shared_ptr<interface::srv::IsValid::Request> request, std::shared_ptr<interface::srv::IsValid::Response> response)
    {
        std::lock_guard<std::mutex> lock(m_state.message_mutex);
        if (request->code == 1)
            response->valid = true;
        else
            response->valid = m_state.localize_success;
        return;
    }
    void publishMapCloud(builtin_interfaces::msg::Time &time)
    {
        if (m_map_cloud_pub->get_subscription_count() < 1)
            return;
        CloudType::Ptr map_cloud = m_localizer->refineMap();
        if (map_cloud->size() < 1)
            return;
        sensor_msgs::msg::PointCloud2 map_cloud_msg;
        pcl::toROSMsg(*map_cloud, map_cloud_msg);
        map_cloud_msg.header.frame_id = m_config.map_frame;
        map_cloud_msg.header.stamp = time;
        m_map_cloud_pub->publish(map_cloud_msg);
    }

private:
    NodeConfig m_config;
    NodeState m_state;

    ICPConfig m_localizer_config;
    std::shared_ptr<ICPLocalizer> m_localizer;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
    rclcpp::TimerBase::SharedPtr m_timer;
    std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>> m_sync;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    rclcpp::Service<interface::srv::Relocalize>::SharedPtr m_reloc_srv;
    rclcpp::Service<interface::srv::IsValid>::SharedPtr m_reloc_check_srv;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_map_cloud_pub;
};
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::spin(std::make_shared<LocalizerNode>());
    }
    catch (const std::exception &error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("localizer_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
