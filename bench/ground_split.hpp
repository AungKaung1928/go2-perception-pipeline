#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <string>
#include <vector>

namespace bench
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

// Per-point result: 0 = kept (obstacle), 1 = ground, 2 = above the band (pass-through only).
enum Label : unsigned char { kKept = 0, kGround = 1, kAbove = 2 };

// KITTI .bin: float32 x y z intensity per point, sensor frame. Intensity is dropped.
Cloud::Ptr read_kitti_bin(const std::string & path);

// Same PCL call as src/ground_filter_node.cpp (PassThrough on z), limits as arguments.
// Points below z_min are labelled ground, points above z_max kAbove.
std::vector<Label> passthrough_split(const Cloud::Ptr & cloud, float z_min, float z_max);

// pcl::SACSegmentation, SACMODEL_PLANE, RANSAC: inliers of the one fitted plane = ground.
// coeffs gets a b c d of a x + b y + c z + d = 0.
std::vector<Label> ransac_split(
  const Cloud::Ptr & cloud, double dist, int max_iter, std::vector<float> * coeffs);
}  // namespace bench
