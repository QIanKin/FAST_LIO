#include "mapping_backend.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include <ceres/ceres.h>
#include <octomap/OcTree.h>
#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>

namespace fast_lio_map
{
namespace
{
using Pose = Eigen::Isometry3d;
using Point = Cloud::PointType;

struct RelativePose
{
    std::size_t from;
    std::size_t to;
    Pose from_to;
};

Cloud::Ptr voxel_filter(const Cloud::ConstPtr &scan, float leaf_size = 0.30f)
{
    auto reduced = pcl::make_shared<Cloud>();
    pcl::VoxelGrid<Point> filter;
    filter.setInputCloud(scan);
    filter.setLeafSize(leaf_size, leaf_size, leaf_size);
    filter.filter(*reduced);
    return reduced;
}

double overlap(const Cloud &source, const Cloud::ConstPtr &target)
{
    pcl::KdTreeFLANN<Point> search;
    search.setInputCloud(target);
    pcl::Indices index(1);
    std::vector<float> distance(1);
    std::size_t matches = 0;
    for (const auto &point : source)
    {
        if (search.nearestKSearch(point, 1, index, distance) == 1 && distance.front() <= 0.30f * 0.30f)
            ++matches;
    }
    return static_cast<double>(matches) / static_cast<double>(source.size());
}

std::optional<Pose> register_scan(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target,
    const Pose &initial, double max_correspondence_distance, double max_fitness, Cloud &aligned)
{
    constexpr int neighbors = 15;
    if (source->size() < 40 || target->size() < 40)
        return std::nullopt;

    pcl::GeneralizedIterativeClosestPoint<Point, Point> registration;
    registration.setCorrespondenceRandomness(neighbors);
    registration.setInputSource(source);
    registration.setInputTarget(target);
    registration.setMaxCorrespondenceDistance(max_correspondence_distance);
    registration.setMaximumIterations(40);
    registration.align(aligned, initial.matrix().cast<float>());
    if (!registration.hasConverged() || !registration.getFinalTransformation().allFinite())
        return std::nullopt;

    const double fitness = registration.getFitnessScore(0.09);
    if (!std::isfinite(fitness) || fitness > max_fitness)
        return std::nullopt;

    return Pose(registration.getFinalTransformation().cast<double>());
}

std::optional<Pose> verify_loop(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target,
                                const Pose &initial)
{
    auto aligned = pcl::make_shared<Cloud>();
    const auto transform = register_scan(source, target, initial, 1.0, 0.04, *aligned);
    if (!transform || overlap(*aligned, target) < 0.50 || overlap(*target, aligned) < 0.50)
        return std::nullopt;

    const Pose correction = initial.inverse() * *transform;
    if (correction.translation().norm() > 1.5 || Eigen::AngleAxisd(correction.rotation()).angle() > 0.35)
        return std::nullopt;
    return transform;
}

std::vector<RelativePose> detect_loops(const std::vector<Keyframe> &frames, const Options &options)
{
    std::vector<RelativePose> loops;
    std::vector<double> travel(frames.size(), 0.0);
    std::vector<Cloud::ConstPtr> registration_scans(frames.size());
    for (std::size_t next = 1; next < frames.size(); ++next)
    {
        travel[next] = travel[next - 1] + (frames[next].world_from_lidar.translation() -
            frames[next - 1].world_from_lidar.translation()).norm();
        if (!loops.empty() && travel[next] - travel[loops.back().to] < 2.0)
            continue;

        std::vector<std::pair<double, std::size_t>> candidates;
        for (std::size_t previous = 0; previous < next; ++previous)
        {
            if (frames[next].stamp - frames[previous].stamp < options.loop_min_separation)
                break;
            if (travel[next] - travel[previous] < 5.0)
                break;

            const double distance = (frames[next].world_from_lidar.translation() -
                frames[previous].world_from_lidar.translation()).norm();
            if (distance <= options.loop_search_radius)
                candidates.emplace_back(distance, previous);
        }
        const auto end = candidates.begin() + std::min<std::size_t>(candidates.size(), 3);
        std::partial_sort(candidates.begin(), end, candidates.end());
        for (auto candidate = candidates.begin(); candidate != end; ++candidate)
        {
            const auto previous = candidate->second;
            if (!registration_scans[next])
                registration_scans[next] = voxel_filter(frames[next].scan);
            if (!registration_scans[previous])
                registration_scans[previous] = voxel_filter(frames[previous].scan);
            const Pose initial = frames[previous].world_from_lidar.inverse() * frames[next].world_from_lidar;
            if (auto matching = verify_loop(registration_scans[next], registration_scans[previous], initial))
            {
                loops.push_back({previous, next, *matching});
                break;
            }
        }
    }
    return loops;
}

struct PoseParameters
{
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
};

// Relative pose residual follows the Ceres 3D pose graph example.
struct RelativePoseError
{
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
    double weight;

    template<typename T>
    bool operator()(const T *p_from, const T *q_from, const T *p_to, const T *q_to, T *residuals) const
    {
        const Eigen::Map<const Eigen::Matrix<T, 3, 1>> from_position(p_from), to_position(p_to);
        const Eigen::Map<const Eigen::Quaternion<T>> from_orientation(q_from), to_orientation(q_to);
        const Eigen::Quaternion<T> predicted = from_orientation.conjugate() * to_orientation;
        const Eigen::Quaternion<T> rotation_error = orientation.cast<T>() * predicted.conjugate();
        Eigen::Map<Eigen::Matrix<T, 6, 1>> error(residuals);
        error.template head<3>() = T(weight) *
            (from_orientation.conjugate() * (to_position - from_position) - position.cast<T>());
        error.template tail<3>() = T(2.0 * weight) * rotation_error.vec();
        return true;
    }
};

void optimize_poses(std::vector<Keyframe> &frames, const std::vector<RelativePose> &loops)
{
    if (loops.empty())
        return;

    std::vector<PoseParameters> poses;
    poses.reserve(frames.size());
    ceres::Problem problem;
    for (const auto &frame : frames)
    {
        poses.push_back({frame.world_from_lidar.translation(),
                         Eigen::Quaterniond(frame.world_from_lidar.rotation()).normalized()});
        auto &pose = poses.back();
        problem.AddParameterBlock(pose.position.data(), 3);
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
        problem.AddParameterBlock(pose.orientation.coeffs().data(), 4, new ceres::EigenQuaternionManifold);
#else
        problem.AddParameterBlock(pose.orientation.coeffs().data(), 4, new ceres::EigenQuaternionParameterization);
#endif
    }
    problem.SetParameterBlockConstant(poses.front().position.data());
    problem.SetParameterBlockConstant(poses.front().orientation.coeffs().data());

    const auto add_edge = [&](const RelativePose &edge, bool loop) {
        auto &from = poses[edge.from];
        auto &to = poses[edge.to];
        const auto error = new RelativePoseError{edge.from_to.translation(),
            Eigen::Quaterniond(edge.from_to.rotation()).normalized(), loop ? 15.0 : 10.0};
        auto *cost = new ceres::AutoDiffCostFunction<RelativePoseError, 6, 3, 4, 3, 4>(error);
        problem.AddResidualBlock(cost, loop ? new ceres::HuberLoss(3.0) : nullptr,
            from.position.data(), from.orientation.coeffs().data(),
            to.position.data(), to.orientation.coeffs().data());
    };
    for (std::size_t i = 1; i < frames.size(); ++i)
        add_edge({i - 1, i, frames[i - 1].world_from_lidar.inverse() * frames[i].world_from_lidar}, false);
    for (const auto &loop : loops)
        add_edge(loop, true);

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    options.max_num_iterations = 50;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable())
        throw std::runtime_error("Pose graph optimization failed: " + summary.BriefReport());

    for (std::size_t i = 0; i < frames.size(); ++i)
    {
        auto &pose = frames[i].world_from_lidar;
        pose.linear() = poses[i].orientation.normalized().toRotationMatrix();
        pose.translation() = poses[i].position;
        if (!pose.matrix().allFinite())
            throw std::runtime_error("Pose graph produced a non-finite pose");
    }
}

struct Observations
{
    std::size_t hits = 0;
    std::size_t free = 0;
};

using Voxel = octomap::OcTreeKey;
using VoxelSet = std::unordered_set<Voxel, Voxel::KeyHash>;

octomap::point3d ray_point(const Eigen::Vector3d &point)
{
    return {static_cast<float>(point.x()), static_cast<float>(point.y()), static_cast<float>(point.z())};
}

Result remove_dynamic_points(const std::vector<Keyframe> &frames, const Options &options)
{
    octomap::OcTree grid(options.free_space_voxel_size);
    std::unordered_map<Voxel, Observations, Voxel::KeyHash> observations;
    std::vector<VoxelSet> hit_voxels(frames.size());
    for (std::size_t i = 0; i < frames.size(); ++i)
    {
        const auto &frame = frames[i];
        for (const auto &point : *frame.scan)
        {
            const Eigen::Vector3d endpoint = frame.world_from_lidar * point.getVector3fMap().cast<double>();
            Voxel voxel;
            if (grid.coordToKeyChecked(endpoint.x(), endpoint.y(), endpoint.z(), voxel) &&
                hit_voxels[i].insert(voxel).second)
                ++observations[voxel].hits;
        }
    }

    // Record free-space evidence per scan, without counting repeated rays through a voxel.
    octomap::KeyRay ray;
    const double surface_margin = 2.0 * options.free_space_voxel_size;
    for (std::size_t i = 0; i < frames.size(); ++i)
    {
        const auto &frame = frames[i];
        const Eigen::Vector3d origin = frame.world_from_lidar.translation();
        VoxelSet free_voxels;
        for (const auto &point : *frame.scan)
        {
            const Eigen::Vector3d direction = frame.world_from_lidar.linear() * point.getVector3fMap().cast<double>();
            const double range = direction.norm();
            const double free_range = std::min(range, options.ray_max_range) - surface_margin;
            if (free_range <= 0.0 || !grid.computeRayKeys(ray_point(origin),
                    ray_point(origin + (free_range / range) * direction), ray))
                continue;

            for (const auto &voxel : ray)
            {
                auto entry = observations.find(voxel);
                if (entry != observations.end() && hit_voxels[i].count(voxel) == 0 && free_voxels.insert(voxel).second)
                    ++entry->second.free;
            }
        }
    }

    Result result;
    for (const auto &frame : frames)
    {
        for (const auto &point : *frame.scan)
        {
            const Eigen::Vector3d endpoint = frame.world_from_lidar * point.getVector3fMap().cast<double>();
            Voxel voxel;
            if (grid.coordToKeyChecked(endpoint.x(), endpoint.y(), endpoint.z(), voxel))
            {
                const auto entry = observations.find(voxel);
                if (entry != observations.end() && entry->second.free > entry->second.hits &&
                    entry->second.free >= static_cast<std::size_t>(options.min_free_observations))
                {
                    ++result.removed_points;
                    continue;
                }
            }
            auto world_point = point;
            world_point.getVector3fMap() = endpoint.cast<float>();
            result.cloud.push_back(world_point);
        }
    }
    return result;
}
}

Cloud assemble_map(const std::vector<Keyframe> &frames)
{
    Cloud map;
    for (const auto &frame : frames)
    {
        Cloud scan;
        const Eigen::Matrix4f transform = frame.world_from_lidar.matrix().cast<float>();
        pcl::transformPointCloud(*frame.scan, scan, transform);
        map += scan;
    }
    return map;
}

Result build_map(std::vector<Keyframe> frames, const Options &options)
{
    std::vector<RelativePose> loops;
    if (options.loop_closure)
    {
        loops = detect_loops(frames, options);
        optimize_poses(frames, loops);
    }
    Result result;
    if (options.remove_dynamic)
        result = remove_dynamic_points(frames, options);
    else
        result.cloud = assemble_map(frames);
    result.loop_count = loops.size();
    return result;
}

PriorMap load_prior_map(const std::string &path, double voxel_size)
{
    pcl::PCLPointCloud2 blob;
    Eigen::Vector4f origin = Eigen::Vector4f::Zero();
    Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();
    int version = 0;
    if (path.empty() || pcl::io::loadPCDFile(path, blob, origin, orientation, version) < 0)
        throw std::runtime_error("Cannot read localization PCD: " + path);

    for (const auto *axis : {"x", "y", "z"})
    {
        const auto index = pcl::getFieldIndex(blob, axis);
        if (index < 0 || blob.fields[index].datatype != pcl::PCLPointField::FLOAT32 || blob.fields[index].count != 1)
            throw std::runtime_error("Localization PCD must provide XYZ float fields: " + path);
    }

    pcl::PointCloud<pcl::PointXYZ> coordinates;
    pcl::fromPCLPointCloud2(blob, coordinates);
    auto points = pcl::make_shared<Cloud>();
    points->reserve(coordinates.size());
    for (const auto &point : coordinates)
    {
        if (!point.getVector3fMap().allFinite())
            continue;
        Point converted{};
        converted.getVector3fMap() = point.getVector3fMap();
        points->push_back(converted);
    }

    auto reduced = voxel_filter(points, static_cast<float>(voxel_size));
    if (reduced->size() < 40)
        throw std::runtime_error("Localization PCD has too few usable points: " + path);
    if (!origin.head<3>().allFinite() || !orientation.coeffs().allFinite() || orientation.norm() < 1e-6f)
        throw std::runtime_error("Invalid VIEWPOINT in localization PCD: " + path);

    Pose start = Pose::Identity();
    start.translation() = origin.head<3>().cast<double>();
    start.linear() = orientation.normalized().toRotationMatrix().cast<double>();
    return {reduced, start};
}

std::optional<Pose> align_to_prior(const PriorMap &map, const Cloud::ConstPtr &scan,
    const Pose &odom_from_lidar, const Eigen::Vector3d &gravity, double radius, double min_overlap)
{
    if (!gravity.allFinite() || gravity.norm() < 1e-6 || !odom_from_lidar.matrix().allFinite())
        return std::nullopt;

    // Keep IMU roll and pitch, and take the starting position and heading from the PCD VIEWPOINT.
    const Eigen::Matrix3d level_from_lidar = Eigen::Quaterniond::FromTwoVectors(-gravity, Eigen::Vector3d::UnitZ())
        .toRotationMatrix() * odom_from_lidar.rotation();
    const auto heading = [](const Eigen::Matrix3d &rotation) {
        return std::atan2(rotation(1, 0), rotation(0, 0));
    };
    Pose seed = map.start_pose;
    seed.linear() = Eigen::AngleAxisd(heading(map.start_pose.rotation()) - heading(level_from_lidar),
        Eigen::Vector3d::UnitZ()).toRotationMatrix() * level_from_lidar;

    auto local_map = pcl::make_shared<Cloud>();
    const double radius_squared = radius * radius;
    for (const auto &point : *map.cloud)
    {
        if ((point.getVector3fMap().cast<double>() - seed.translation()).squaredNorm() <= radius_squared)
            local_map->push_back(point);
    }
    auto near_scan = pcl::make_shared<Cloud>();
    const double scan_radius_squared = (radius - 3.0) * (radius - 3.0);
    for (const auto &point : *scan)
    {
        if (point.getVector3fMap().allFinite() && point.getVector3fMap().squaredNorm() <= scan_radius_squared)
            near_scan->push_back(point);
    }
    if (near_scan->size() < 40 || local_map->size() < 40)
        return std::nullopt;

    const auto source = voxel_filter(near_scan);
    const auto target = voxel_filter(local_map);
    Cloud aligned;
    const auto match = register_scan(source, target, seed, 2.0, 0.06, aligned);
    if (!match || overlap(aligned, target) < min_overlap)
        return std::nullopt;

    const Pose correction = seed.inverse() * *match;
    if (correction.translation().norm() > 3.0 || Eigen::AngleAxisd(correction.rotation()).angle() > 0.52)
        return std::nullopt;
    return *match * odom_from_lidar.inverse();
}
}
