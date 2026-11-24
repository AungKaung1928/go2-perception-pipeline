// Known-answer test: flat ground plane at the KITTI sensor height plus one box on it.
// Both methods must call exactly the plane ground and exactly the box kept.
#include "ground_split.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>

namespace
{
int fails = 0;
void expect(bool ok, const char * what)
{
  std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
  fails += !ok;
}
size_t n(const std::vector<bench::Label> & l, bench::Label v)
{
  size_t c = 0;
  for (auto x : l) {c += x == v;}
  return c;
}
}  // namespace

int main()
{
  bench::Cloud::Ptr c(new bench::Cloud);
  for (int i = 0; i < 50; ++i) {      // 2500 ground points, 10 x 10 m, z = -1.73
    for (int j = 0; j < 50; ++j) {c->push_back(pcl::PointXYZ(0.2f * i, -5.f + 0.2f * j, -1.73f));}
  }
  for (int i = 0; i < 5; ++i) {       // 125 box points, z from -1.4 to -0.6 (>= 0.33 m above ground)
    for (int j = 0; j < 5; ++j) {
      for (int k = 0; k < 5; ++k) {c->push_back(pcl::PointXYZ(4.f + 0.1f * i, 0.1f * j, -1.4f + 0.2f * k));}
    }
  }
  c->push_back(pcl::PointXYZ(3.f, 0.f, 6.f));  // 1 point above the node's 5.0 m limit

  const auto pt = bench::passthrough_split(c, -1.53f, 5.0f);
  expect(n(pt, bench::kGround) == 2500, "pass-through: 2500 ground");
  expect(n(pt, bench::kKept) == 125, "pass-through: 125 kept (box)");
  expect(n(pt, bench::kAbove) == 1, "pass-through: 1 above 5.0 m");

  std::vector<float> co;
  const auto rs = bench::ransac_split(c, 0.2, 1000, &co);
  expect(n(rs, bench::kGround) == 2500, "ransac: 2500 ground");
  expect(n(rs, bench::kKept) == 126, "ransac: 126 kept (box + high point)");
  expect(co.size() == 4 && std::abs(std::abs(co[2]) - 1.f) < 1e-3f, "ransac: plane normal is z");

  // Reader: two points written as KITTI float32 x y z i.
  const char * tmp = "test_two_points.bin";
  const float raw[8] = {1, 2, 3, 0.5f, -4, 5, -6, 0.1f};
  std::ofstream(tmp, std::ios::binary).write(reinterpret_cast<const char *>(raw), sizeof(raw));
  const auto r = bench::read_kitti_bin(tmp);
  expect(r->size() == 2 && (*r)[1].x == -4.f && (*r)[1].z == -6.f, "reader: 2 points, xyz kept");
  std::remove(tmp);
  return fails ? EXIT_FAILURE : EXIT_SUCCESS;
}
