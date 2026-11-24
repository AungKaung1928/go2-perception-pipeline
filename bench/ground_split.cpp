#include "ground_split.hpp"

#include <pcl/filters/passthrough.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <fstream>
#include <stdexcept>

namespace bench
{
Cloud::Ptr read_kitti_bin(const std::string & path)
{
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  if (!f) {throw std::runtime_error("cannot open " + path);}
  const auto bytes = static_cast<size_t>(f.tellg());
  if (bytes % (4 * sizeof(float)) != 0) {throw std::runtime_error("not a KITTI .bin: " + path);}
  std::vector<float> buf(bytes / sizeof(float));
  f.seekg(0);
  f.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(bytes));
  Cloud::Ptr cloud(new Cloud);
  cloud->reserve(buf.size() / 4);
  for (size_t i = 0; i < buf.size(); i += 4) {
    cloud->push_back(pcl::PointXYZ(buf[i], buf[i + 1], buf[i + 2]));
  }
  return cloud;
}

std::vector<Label> passthrough_split(const Cloud::Ptr & cloud, float z_min, float z_max)
{
  pcl::PassThrough<pcl::PointXYZ> pass;
  pass.setInputCloud(cloud);
  pass.setFilterFieldName("z");
  pass.setFilterLimits(z_min, z_max);
  pcl::Indices kept;
  pass.filter(kept);

  // Not kept = removed by the node; below z_min is what the node calls ground.
  std::vector<Label> out(cloud->size());
  for (size_t i = 0; i < cloud->size(); ++i) {
    out[i] = (*cloud)[i].z < z_min ? kGround : kAbove;
  }
  for (auto i : kept) {out[i] = kKept;}
  return out;
}

std::vector<Label> ransac_split(
  const Cloud::Ptr & cloud, double dist, int max_iter, std::vector<float> * coeffs)
{
  // random = false: PCL seeds its RNG with 12345 (pcl/sample_consensus/sac.h), so reruns give the same plane.
  pcl::SACSegmentation<pcl::PointXYZ> seg(false);
  seg.setOptimizeCoefficients(true);
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(dist);
  seg.setMaxIterations(max_iter);
  seg.setInputCloud(cloud);
  pcl::PointIndices inliers;
  pcl::ModelCoefficients model;
  seg.segment(inliers, model);

  std::vector<Label> out(cloud->size(), kKept);
  for (auto i : inliers.indices) {out[i] = kGround;}
  if (coeffs) {*coeffs = model.values;}
  return out;
}
}  // namespace bench
