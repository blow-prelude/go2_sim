/**
 * @file mid360_points_plugin.cpp
 * @brief Mid-360 激光雷达点云仿真插件实现
 *
 * 实现基于真实扫描模式的 Livox Mid-360 激光雷达仿真
 * 发布 ROS2 PointCloud2 和 Livox CustomMsg 消息
 */

#include <rclcpp/rclcpp.hpp>
#include <gazebo_ros/node.hpp>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/MultiRayShape.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/transport/Node.hh>

#include "mid360_simulation/mid360_points_plugin.h"
#include "mid360_simulation/csv_reader.hpp"
#include "mid360_simulation/mid360_ode_multiray_shape.h"

namespace gazebo
{

// 注册 Gazebo 传感器插件
GZ_REGISTER_SENSOR_PLUGIN(Mid360PointsPlugin)

//==============================================================================
// 构造函数和析构函数
//==============================================================================

Mid360PointsPlugin::Mid360PointsPlugin() {}

Mid360PointsPlugin::~Mid360PointsPlugin() {}

//==============================================================================
// 辅助函数: 将 CSV 数据转换为旋转信息
//==============================================================================

/**
 * @brief 将 CSV 数据转换为扫描旋转信息
 * @param datas CSV 原始数据 [index, azimuth_deg, zenith_deg]
 * @param infos 输出的旋转信息列表
 */
static void convertDataToRotateInfo(
    const std::vector<std::vector<double>>& datas,
    std::vector<RotateInfo>& infos)
{
    infos.reserve(datas.size());
    constexpr double deg_to_rad = M_PI / 180.0;

    for (const auto& data : datas)
    {
        if (data.size() == 3)
        {
            RotateInfo info;
            info.azimuth = data[1] * deg_to_rad;
            // 转换为标准右手坐标系角度
            info.zenith = data[2] * deg_to_rad - M_PI_2;
            infos.push_back(info);
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("Mid360Plugin"),
                         "CSV 数据格式错误: 期望 3 列，实际 %zu 列", data.size());
        }
    }
}

//==============================================================================
// 插件加载
//==============================================================================

void Mid360PointsPlugin::Load(sensors::SensorPtr _parent, sdf::ElementPtr sdf)
{
    // 获取 ROS2 节点
    rosNode_ = gazebo_ros::Node::Get(sdf);

    // 读取扫描模式 CSV 文件
    std::vector<std::vector<double>> datas;
    std::string file_name = sdf->Get<std::string>("csv_file_name");
    RCLCPP_INFO(rclcpp::get_logger("Mid360Plugin"),
                "加载扫描模式文件: %s", file_name.c_str());

    if (!mid360_simulation::CsvReader::ReadCsvFile(file_name, datas))
    {
        RCLCPP_ERROR(rclcpp::get_logger("Mid360Plugin"),
                     "无法读取 CSV 文件: %s", file_name.c_str());
        return;
    }

    // 保存 SDF 配置
    sdfPtr_ = sdf;
    auto rayElem = sdfPtr_->GetElement("ray");
    auto rangeElem = rayElem->GetElement("range");

    // 初始化传感器
    raySensor_ = _parent;
    auto curr_scan_topic = sdf->Get<std::string>("topic");
    RCLCPP_INFO(rclcpp::get_logger("Mid360Plugin"),
                "ROS 话题: %s", curr_scan_topic.c_str());

    // 获取坐标系名称
    childName_ = raySensor_->Name();
    parentName_ = raySensor_->ParentName();
    size_t delimiter_pos = parentName_.find("::");
    parentName_ = parentName_.substr(delimiter_pos + 2);

    // 初始化 Gazebo 传输节点
    gazeboNode_ = transport::NodePtr(new transport::Node());
    gazeboNode_->Init(raySensor_->WorldName());

    // 创建 ROS2 PointCloud2 发布器
    cloudPub_ = rosNode_->create_publisher<sensor_msgs::msg::PointCloud2>(
        curr_scan_topic, 10);
    customPub_ = rosNode_->create_publisher<livox_ros_driver2::msg::CustomMsg>(
        curr_scan_topic + "_custom", 10);

    // 创建 Gazebo 内部扫描消息发布器
    scanPub_ = gazeboNode_->Advertise<msgs::LaserScanStamped>(
        curr_scan_topic + "laserscan", 50);

    // 转换扫描模式数据
    scanInfos_.clear();
    convertDataToRotateInfo(datas, scanInfos_);
    RCLCPP_INFO(rclcpp::get_logger("Mid360Plugin"),
                "扫描点数: %zu", scanInfos_.size());
    maxPointSize_ = scanInfos_.size();

    // 加载基类
    RayPlugin::Load(_parent, sdfPtr_);
    laserMsg_.mutable_scan()->set_frame(_parent->ParentName());

    // 获取父实体
    parentEntity_ = this->world->EntityByName(_parent->ParentName());

    // 创建激光碰撞体
    auto physics = world->Physics();
    laserCollision_ = physics->CreateCollision("multiray", _parent->ParentName());
    laserCollision_->SetName("mid360_ray_collision");
    laserCollision_->SetRelativePose(_parent->Pose());
    laserCollision_->SetInitialRelativePose(_parent->Pose());

    // 创建多射线形状
    rayShape_.reset(new physics::Mid360OdeMultiRayShape(laserCollision_));
    laserCollision_->SetShape(rayShape_);

    // 读取采样参数
    samplesStep_ = sdfPtr_->Get<int>("samples");
    downSample_ = sdfPtr_->Get<int>("downsample");
    if (downSample_ < 1) downSample_ = 1;

    RCLCPP_INFO(rclcpp::get_logger("Mid360Plugin"),
                "采样数: %ld, 降采样: %ld", samplesStep_, downSample_);

    // 初始化射线形状
    rayShape_->RayShapes().reserve(samplesStep_ / downSample_);
    rayShape_->Load(sdfPtr_);
    rayShape_->Init();

    // 读取测距范围
    minDist_ = rangeElem->Get<double>("min");
    maxDist_ = rangeElem->Get<double>("max");

    // 创建初始射线
    auto offset = laserCollision_->RelativePose();
    ignition::math::Vector3d start_point, end_point;

    for (int j = 0; j < samplesStep_; j += downSample_)
    {
        int index = j % maxPointSize_;
        auto& rotate_info = scanInfos_[index];

        ignition::math::Quaterniond ray;
        ray.Euler(ignition::math::Vector3d(0.0, rotate_info.zenith, rotate_info.azimuth));
        auto axis = offset.Rot() * ray * ignition::math::Vector3d(1.0, 0.0, 0.0);

        start_point = minDist_ * axis + offset.Pos();
        end_point = maxDist_ * axis + offset.Pos();
        rayShape_->AddRay(start_point, end_point);
    }

    RCLCPP_INFO(rclcpp::get_logger("Mid360Plugin"), "Mid-360 仿真插件加载完成");
}

//==============================================================================
// 新扫描数据回调
//==============================================================================

void Mid360PointsPlugin::OnNewLaserScans()
{
    if (!rayShape_) return;

    // 初始化射线扫描点对
    std::vector<std::pair<int, RotateInfo>> points_pair;
    InitializeRays(points_pair, rayShape_);
    rayShape_->Update();

    // 一次射线更新是一个快照，所有点共享同一仿真时刻。
    const auto sample_time = world->SimTime();
    msgs::Set(laserMsg_.mutable_time(), sample_time);
    msgs::LaserScan* scan = laserMsg_.mutable_scan();
    InitializeScan(scan);

    // 创建 PointCloud2 消息 (PointXYZI + timestamp 格式)
    const double timestamp = sample_time.Double();
    sensor_msgs::msg::PointCloud2 cloud2;
    cloud2.header.stamp.sec = sample_time.sec;
    cloud2.header.stamp.nanosec = sample_time.nsec;
    cloud2.header.frame_id = raySensor_->Name();

    livox_ros_driver2::msg::CustomMsg custom;
    custom.header = cloud2.header;
    custom.timebase = static_cast<uint64_t>(sample_time.sec) * 1000000000ULL + sample_time.nsec;
    custom.points.reserve(points_pair.size());

    // 设置点云字段 (x, y, z, intensity, timestamp)
    cloud2.fields.resize(5);
    cloud2.fields[0].name = "x";
    cloud2.fields[0].offset = 0;
    cloud2.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud2.fields[0].count = 1;
    cloud2.fields[1].name = "y";
    cloud2.fields[1].offset = 4;
    cloud2.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud2.fields[1].count = 1;
    cloud2.fields[2].name = "z";
    cloud2.fields[2].offset = 8;
    cloud2.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud2.fields[2].count = 1;
    cloud2.fields[3].name = "intensity";
    cloud2.fields[3].offset = 12;
    cloud2.fields[3].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud2.fields[3].count = 1;
    cloud2.fields[4].name = "timestamp";
    cloud2.fields[4].offset = 16;
    cloud2.fields[4].datatype = sensor_msgs::msg::PointField::FLOAT64;
    cloud2.fields[4].count = 1;

    cloud2.point_step = 24;  // 4 floats (16 bytes) + 1 double (8 bytes)
    cloud2.height = 1;
    cloud2.is_dense = true;
    cloud2.is_bigendian = false;

    // 收集同一组有效点到两种消息。ODE 返回的是从射线起点到命中点的距离。
    cloud2.data.reserve(points_pair.size() * cloud2.point_step);
    for (const auto& pair : points_pair)
    {
        const auto range = rayShape_->GetRange(pair.first) + minDist_;
        if (!(range > minDist_ && range < maxDist_))
        {
            continue;
        }

        const auto& rotate_info = pair.second;
        ignition::math::Quaterniond ray;
        ray.Euler(ignition::math::Vector3d(0.0, rotate_info.zenith, rotate_info.azimuth));
        auto axis = ray * ignition::math::Vector3d(1.0, 0.0, 0.0);
        auto point = range * axis;

        auto& livox_point = custom.points.emplace_back();
        livox_point.x = static_cast<float>(point.X());
        livox_point.y = static_cast<float>(point.Y());
        livox_point.z = static_cast<float>(point.Z());
        livox_point.reflectivity = 100;
        livox_point.offset_time = 0;
        livox_point.line = 0;
        livox_point.tag = 0;

        const float intensity = livox_point.reflectivity;
        const size_t offset = cloud2.data.size();
        cloud2.data.resize(offset + cloud2.point_step);
        auto* data = cloud2.data.data() + offset;
        memcpy(data, &livox_point.x, sizeof(float));
        memcpy(data + 4, &livox_point.y, sizeof(float));
        memcpy(data + 8, &livox_point.z, sizeof(float));
        memcpy(data + 12, &intensity, sizeof(float));
        memcpy(data + 16, &timestamp, sizeof(double));
    }

    custom.point_num = custom.points.size();
    cloud2.width = custom.point_num;
    cloud2.row_step = cloud2.point_step * cloud2.width;

    // 发布 Gazebo 内部消息
    if (scanPub_ && scanPub_->HasConnections())
    {
        scanPub_->Publish(laserMsg_);
    }

    // 发布 ROS2 PointCloud2 消息
    cloudPub_->publish(cloud2);
    customPub_->publish(custom);
}

//==============================================================================
// 初始化射线
//==============================================================================

void Mid360PointsPlugin::InitializeRays(
    std::vector<std::pair<int, RotateInfo>>& points_pair,
    boost::shared_ptr<physics::Mid360OdeMultiRayShape>& ray_shape)
{
    auto& rays = ray_shape->RayShapes();
    ignition::math::Vector3d start_point, end_point;
    ignition::math::Quaterniond ray;
    auto offset = laserCollision_->RelativePose();

    int64_t end_index = currStartIndex_ + samplesStep_;
    size_t ray_index = 0;
    auto ray_size = rays.size();
    points_pair.reserve(rays.size());

    for (int64_t k = currStartIndex_; k < end_index; k += downSample_)
    {
        auto index = k % maxPointSize_;
        auto& rotate_info = scanInfos_[index];

        ray.Euler(ignition::math::Vector3d(0.0, rotate_info.zenith, rotate_info.azimuth));
        auto axis = offset.Rot() * ray * ignition::math::Vector3d(1.0, 0.0, 0.0);

        start_point = minDist_ * axis + offset.Pos();
        end_point = maxDist_ * axis + offset.Pos();

        if (ray_index < ray_size)
        {
            rays[ray_index]->SetPoints(start_point, end_point);
            points_pair.emplace_back(ray_index, rotate_info);
        }
        ray_index++;
    }

    currStartIndex_ += samplesStep_;
}

//==============================================================================
// 初始化扫描消息
//==============================================================================

void Mid360PointsPlugin::InitializeScan(msgs::LaserScan*& scan)
{
    msgs::Set(scan->mutable_world_pose(),
              raySensor_->Pose() + parentEntity_->WorldPose());

    scan->set_angle_min(AngleMin().Radian());
    scan->set_angle_max(AngleMax().Radian());
    scan->set_angle_step(AngleResolution());
    scan->set_count(RangeCount());

    scan->set_vertical_angle_min(VerticalAngleMin().Radian());
    scan->set_vertical_angle_max(VerticalAngleMax().Radian());
    scan->set_vertical_angle_step(VerticalAngleResolution());
    scan->set_vertical_count(VerticalRangeCount());

    scan->set_range_min(RangeMin());
    scan->set_range_max(RangeMax());

    scan->clear_ranges();
    scan->clear_intensities();

    unsigned int rangeCount = RangeCount();
    unsigned int verticalRangeCount = VerticalRangeCount();

    for (unsigned int j = 0; j < verticalRangeCount; ++j)
    {
        for (unsigned int i = 0; i < rangeCount; ++i)
        {
            scan->add_ranges(0);
            scan->add_intensities(0);
        }
    }
}

//==============================================================================
// 角度和范围获取方法
//==============================================================================

ignition::math::Angle Mid360PointsPlugin::AngleMin() const
{
    return rayShape_ ? rayShape_->MinAngle() : ignition::math::Angle(-1);
}

ignition::math::Angle Mid360PointsPlugin::AngleMax() const
{
    return rayShape_ ? ignition::math::Angle(rayShape_->MaxAngle().Radian())
                     : ignition::math::Angle(-1);
}

double Mid360PointsPlugin::AngleResolution() const
{
    return (AngleMax() - AngleMin()).Radian() / (RangeCount() - 1);
}

double Mid360PointsPlugin::RangeMin() const
{
    return minDist_;
}

double Mid360PointsPlugin::RangeMax() const
{
    return maxDist_;
}

double Mid360PointsPlugin::RangeResolution() const
{
    return rayShape_ ? rayShape_->GetResRange() : -1;
}

int Mid360PointsPlugin::RayCount() const
{
    return rayShape_ ? rayShape_->GetSampleCount() : -1;
}

int Mid360PointsPlugin::RangeCount() const
{
    return rayShape_ ? rayShape_->GetSampleCount() * rayShape_->GetScanResolution() : -1;
}

int Mid360PointsPlugin::VerticalRayCount() const
{
    return rayShape_ ? rayShape_->GetVerticalSampleCount() : -1;
}

int Mid360PointsPlugin::VerticalRangeCount() const
{
    return rayShape_ ? rayShape_->GetVerticalSampleCount() * rayShape_->GetVerticalScanResolution() : -1;
}

ignition::math::Angle Mid360PointsPlugin::VerticalAngleMin() const
{
    return rayShape_ ? ignition::math::Angle(rayShape_->VerticalMinAngle().Radian())
                     : ignition::math::Angle(-1);
}

ignition::math::Angle Mid360PointsPlugin::VerticalAngleMax() const
{
    return rayShape_ ? ignition::math::Angle(rayShape_->VerticalMaxAngle().Radian())
                     : ignition::math::Angle(-1);
}

double Mid360PointsPlugin::VerticalAngleResolution() const
{
    return (VerticalAngleMax() - VerticalAngleMin()).Radian() / (VerticalRangeCount() - 1);
}

} // namespace gazebo
