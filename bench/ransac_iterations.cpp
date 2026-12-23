// ransac_iterations <scan.bin>... : how many RANSAC iterations PCL really runs before it stops early.
// Same settings as ransac_split(): 0.2 m, at most 1000 iterations, PCL's default 0.99 confidence, fixed seed.
#include "ground_split.hpp"

#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_plane.h>

#include <cstdio>
#include <memory>

struct Ransac : pcl::RandomSampleConsensus<pcl::PointXYZ>
{
  using RandomSampleConsensus::RandomSampleConsensus;
  int iterations() const {return iterations_;}
};

int main(int argc, char ** argv)
{
  for (int k = 1; k < argc; ++k) {
    const bench::Cloud::Ptr cloud = bench::read_kitti_bin(argv[k]);
    Ransac r(std::make_shared<pcl::SampleConsensusModelPlane<pcl::PointXYZ>>(cloud, false), 0.2);
    r.setMaxIterations(1000);
    r.setProbability(0.99);
    r.computeModel();
    std::printf("%s %d\n", argv[k], r.iterations());
  }
  return 0;
}
