#pragma once
#include "commons.h"
#include <cstddef>
#include <filesystem>
#include <string>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include <pcl/filters/voxel_grid.h>

struct ICPConfig
{
    double refine_scan_resolution = 0.1;
    double refine_map_resolution = 0.1;
    double refine_score_thresh = 0.1;
    int refine_max_iteration = 10;
    double refine_max_correspondence_distance = 0.5;

    double rough_scan_resolution = 0.25;
    double rough_map_resolution = 0.25;
    double rough_score_thresh = 0.2;
    int rough_max_iteration = 5;
    double rough_max_correspondence_distance = 2.0;

    double init_probe_xy_m = 0.8;
    double init_probe_yaw_deg = 15.0;
    double init_ambiguity_score_delta = 0.02;
};

struct AlignDiagnostics
{
    std::string stage;
    std::string reason;
    double score = 0.0;
    double thresh = 0.0;
    double rough_score = 0.0;
    double refine_score = 0.0;
};

class ICPLocalizer
{
public:
    ICPLocalizer(const ICPConfig &config);
    
    bool loadMap(const std::string &path);
    
    void setInput(const CloudType::Ptr &cloud);

    bool align(M4F &guess, bool search = false, bool check_ambiguity = true);
    const AlignDiagnostics &diagnostics() const { return m_diagnostics; }
    std::size_t mapPoints() const { return m_map_points; }
    ICPConfig &config() { return m_config; }
    CloudType::Ptr roughMap() { return m_rough_tgt; }
    CloudType::Ptr refineMap() { return m_refine_tgt; }


private:
    ICPConfig m_config;
    pcl::VoxelGrid<PointType> m_voxel_filter;
    pcl::IterativeClosestPoint<PointType, PointType> m_refine_icp;
    pcl::IterativeClosestPoint<PointType, PointType> m_rough_icp;
    CloudType::Ptr m_refine_inp;
    CloudType::Ptr m_rough_inp;
    CloudType::Ptr m_refine_tgt;
    CloudType::Ptr m_rough_tgt;
    std::string m_pcd_path;
    AlignDiagnostics m_diagnostics;
    std::size_t m_map_points = 0;
};