#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fast_lio_map
{
using Cloud = pcl::PointCloud<pcl::PointXYZINormal>;

struct Keyframe
{
    Cloud::ConstPtr scan;
    Eigen::Isometry3d world_from_lidar;
    double stamp;
};

struct Options
{
    bool loop_closure = true;
    double loop_search_radius = 3.0;
    double loop_min_separation = 8.0;
    bool remove_dynamic = true;
    double free_space_voxel_size = 0.20;
    double ray_max_range = 30.0;
    int min_free_observations = 3;
};

struct Result
{
    Cloud cloud;
    std::size_t loop_count = 0;
    std::size_t removed_points = 0;
};

struct PriorMap
{
    Cloud::ConstPtr cloud;
    Eigen::Isometry3d start_pose;
    pcl::KdTreeFLANN<Cloud::PointType>::Ptr search;
};

Cloud assemble_map(const std::vector<Keyframe> &frames);
Result build_map(std::vector<Keyframe> frames, const Options &options);
PriorMap load_prior_map(const std::string &path, double voxel_size);
std::optional<Eigen::Isometry3d> align_scan_to_prior(const PriorMap &map, const Cloud::ConstPtr &scan,
    const Eigen::Isometry3d &map_from_body_guess, double radius, double min_overlap, bool initial_alignment,
    int max_iterations);
}
