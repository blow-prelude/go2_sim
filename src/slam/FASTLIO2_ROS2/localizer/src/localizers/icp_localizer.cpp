#include "icp_localizer.h"

#include <algorithm>
#include <limits>
#include <vector>

namespace
{
constexpr double kDegToRad = 0.017453292519943295;

double seedAngle(const M4F &a, const M4F &b)
{
    M3F rotation = a.block<3, 3>(0, 0).transpose() * b.block<3, 3>(0, 0);
    return Eigen::AngleAxisf(rotation).angle();
}

struct RoughResult
{
    M4F pose;
    double score;
};
}

ICPLocalizer::ICPLocalizer(const ICPConfig &config) : m_config(config)
{
    m_refine_inp.reset(new CloudType);
    m_refine_tgt.reset(new CloudType);
    m_rough_inp.reset(new CloudType);
    m_rough_tgt.reset(new CloudType);
}
bool ICPLocalizer::loadMap(const std::string &path)
{
    if (!std::filesystem::exists(path))
    {
        std::cerr << "Map file not found: " << path << std::endl;
        return false;
    }
    pcl::PCDReader reader;
    CloudType::Ptr cloud(new CloudType);
    reader.read(path, *cloud);
    m_map_points = cloud->size();
    if (m_config.refine_map_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.refine_map_resolution, m_config.refine_map_resolution, m_config.refine_map_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_refine_tgt);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_refine_tgt);
    }

    if (m_config.rough_map_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.rough_map_resolution, m_config.rough_map_resolution, m_config.rough_map_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_rough_tgt);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_rough_tgt);
    }
    return true;
}
void ICPLocalizer::setInput(const CloudType::Ptr &cloud)
{
    if (m_config.refine_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.refine_scan_resolution, m_config.refine_scan_resolution, m_config.refine_scan_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_refine_inp);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_refine_inp);
    }

    if (m_config.rough_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.rough_scan_resolution, m_config.rough_scan_resolution, m_config.rough_scan_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_rough_inp);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_rough_inp);
    }
}

bool ICPLocalizer::align(M4F &guess, bool search, bool check_ambiguity)
{
    m_diagnostics = AlignDiagnostics{};
    CloudType::Ptr aligned_cloud(new CloudType);
    if (m_refine_tgt->size() == 0 || m_rough_tgt->size() == 0)
    {
        m_diagnostics.stage = "map";
        m_diagnostics.reason = "empty_map";
        return false;
    }

    std::vector<M4F> seeds{guess};
    if (search)
    {
        const float dxy = static_cast<float>(m_config.init_probe_xy_m);
        const float dyaw = static_cast<float>(m_config.init_probe_yaw_deg * kDegToRad);
        auto probe = [&](float dx, float dy, float yaw_off) {
            M4F seed = guess;
            seed(0, 3) += dx;
            seed(1, 3) += dy;
            if (yaw_off != 0.0f)
                seed.block<3, 3>(0, 0) = Eigen::AngleAxisf(yaw_off, Eigen::Vector3f::UnitZ()).toRotationMatrix()
                                         * guess.block<3, 3>(0, 0);
            seeds.push_back(seed);
        };
        probe(dxy, 0, 0);
        probe(-dxy, 0, 0);
        probe(0, dxy, 0);
        probe(0, -dxy, 0);
        probe(0, 0, dyaw);
        probe(0, 0, -dyaw);
    }

    m_rough_icp.setMaximumIterations(m_config.rough_max_iteration);
    m_rough_icp.setMaxCorrespondenceDistance(m_config.rough_max_correspondence_distance);
    m_rough_icp.setInputSource(m_rough_inp);
    m_rough_icp.setInputTarget(m_rough_tgt);
    std::vector<RoughResult> rough;
    double best_fail_score = std::numeric_limits<double>::max();
    bool converged_any = false;
    for (const auto &seed : seeds)
    {
        m_rough_icp.align(*aligned_cloud, seed);
        if (!m_rough_icp.hasConverged())
            continue;
        converged_any = true;
        const double score = static_cast<double>(m_rough_icp.getFitnessScore());
        if (score > m_config.rough_score_thresh)
        {
            best_fail_score = std::min(best_fail_score, score);
            continue;
        }
        rough.push_back({m_rough_icp.getFinalTransformation(), score});
    }
    if (rough.empty())
    {
        m_diagnostics.stage = "rough";
        m_diagnostics.reason = converged_any ? "score" : "converge";
        m_diagnostics.score = best_fail_score == std::numeric_limits<double>::max() ? 0.0 : best_fail_score;
        m_diagnostics.thresh = m_config.rough_score_thresh;
        return false;
    }
    std::sort(rough.begin(), rough.end(),
              [](const RoughResult &a, const RoughResult &b) { return a.score < b.score; });
    m_diagnostics.rough_score = rough.front().score;

    if (search && check_ambiguity)
    {
        const double yaw_limit = m_config.init_probe_yaw_deg * kDegToRad;
        for (std::size_t i = 1; i < rough.size(); ++i)
        {
            const double gap = rough[i].score - rough.front().score;
            const double shift = (rough[i].pose.block<3, 1>(0, 3) - rough.front().pose.block<3, 1>(0, 3)).norm();
            const double turn = seedAngle(rough.front().pose, rough[i].pose);
            if (gap <= m_config.init_ambiguity_score_delta &&
                (shift > m_config.init_probe_xy_m || turn > yaw_limit))
            {
                m_diagnostics.stage = "seed";
                m_diagnostics.reason = "ambiguous";
                m_diagnostics.score = gap;
                m_diagnostics.thresh = m_config.init_ambiguity_score_delta;
                return false;
            }
        }
    }

    m_refine_icp.setMaximumIterations(m_config.refine_max_iteration);
    m_refine_icp.setMaxCorrespondenceDistance(m_config.refine_max_correspondence_distance);
    m_refine_icp.setInputSource(m_refine_inp);
    m_refine_icp.setInputTarget(m_refine_tgt);
    m_refine_icp.align(*aligned_cloud, rough.front().pose);
    m_diagnostics.stage = "refine";
    m_diagnostics.refine_score = static_cast<double>(m_refine_icp.getFitnessScore());
    m_diagnostics.score = m_diagnostics.refine_score;
    m_diagnostics.thresh = m_config.refine_score_thresh;
    if (!m_refine_icp.hasConverged())
    {
        m_diagnostics.reason = "converge";
        return false;
    }
    if (m_diagnostics.refine_score > m_config.refine_score_thresh)
    {
        m_diagnostics.reason = "score";
        return false;
    }
    m_diagnostics.reason = "ok";
    guess = m_refine_icp.getFinalTransformation();
    return true;
}