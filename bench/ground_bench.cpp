// ground_bench <out.json> <img_dir> <scan.bin>... : pass-through (the node's filter) vs RANSAC plane
// on recorded KITTI scans. Counts, single-thread timing (median of kRuns), one top-down PPM per scan.
// No labels: counts and pictures only, no accuracy.
#include "ground_split.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>

namespace
{
// KITTI Velodyne HDL-64E mounted 1.73 m above ground (Geiger et al., IJRR 2013, Fig. 3).
constexpr float kSensorHeight = 1.73f;
// Ground band: everything within kMargin of the nominal ground. Same value as the RANSAC
// distance, so both methods get the same tolerance.
constexpr float kMargin = 0.2f;
constexpr float kZMax = 5.0f;  // node's upper limit, src/ground_filter_node.cpp:32
constexpr int kRansacIter = 1000;
constexpr int kRuns = 7;

double median_ms(const std::function<void()> & fn)
{
  std::vector<double> t;
  for (int r = 0; r < kRuns; ++r) {
    const auto a = std::chrono::steady_clock::now();
    fn();
    t.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count());
  }
  std::sort(t.begin(), t.end());
  return t[t.size() / 2];
}

size_t count(const std::vector<bench::Label> & l, bench::Label v)
{
  return static_cast<size_t>(std::count(l.begin(), l.end(), v));
}

// Top-down, +-40 m, 0.2 m/px, x forward = up. Left panel pass-through, right panel RANSAC.
// Grey = ground, red = kept (obstacle), blue = above the band.
void write_ppm(
  const std::string & path, const bench::Cloud & c,
  const std::vector<bench::Label> & a, const std::vector<bench::Label> & b)
{
  constexpr int S = 400, G = 10, W = 2 * S + G;
  constexpr float kRange = 40.f;
  std::vector<unsigned char> img(W * S * 3, 255);
  const unsigned char col[3][3] = {{200, 30, 30}, {165, 165, 165}, {30, 60, 200}};
  for (int pass = 0; pass < 2; ++pass) {  // ground first, so obstacles draw on top
    for (size_t i = 0; i < c.size(); ++i) {
      const int px = static_cast<int>((kRange - c[i].y) / (2 * kRange) * S);
      const int py = static_cast<int>((kRange - c[i].x) / (2 * kRange) * S);
      if (px < 0 || px >= S || py < 0 || py >= S) {continue;}
      for (int panel = 0; panel < 2; ++panel) {
        const auto l = panel ? b[i] : a[i];
        if ((l == bench::kGround) != (pass == 0)) {continue;}
        unsigned char * p = &img[(py * W + px + panel * (S + G)) * 3];
        std::copy(col[l], col[l] + 3, p);
      }
    }
  }
  std::ofstream f(path, std::ios::binary);
  f << "P6\n" << W << " " << S << "\n255\n";
  f.write(reinterpret_cast<const char *>(img.data()), static_cast<std::streamsize>(img.size()));
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::cerr << "usage: ground_bench <out.json> <img_dir> <scan.bin>...\n";
    return 2;
  }
  const float z_min = -kSensorHeight + kMargin;
  std::ofstream js(argv[1]);
  char head[512];
  std::snprintf(head, sizeof(head),
    "{\n  \"kind\": \"public replay, qualitative (no labels)\",\n"
    "  \"sensor\": \"Velodyne HDL-64E (KITTI .bin), sensor frame, no tf, no timestamps\",\n"
    "  \"sensor_height_m\": %.2f, \"margin_m\": %.2f,\n"
    "  \"passthrough\": {\"z_min\": %.2f, \"z_max\": %.1f},\n"
    "  \"ransac\": {\"model\": \"SACMODEL_PLANE\", \"distance_m\": %.2f, \"max_iterations\": %d},\n"
    "  \"timing\": \"filter call plus one label per point (no file I/O), 1 thread, median of %d runs\",\n"
    "  \"scans\": [\n",
    kSensorHeight, kMargin, z_min, kZMax, kMargin, kRansacIter, kRuns);
  js << head;
  for (int k = 3; k < argc; ++k) {
    const std::string path = argv[k];
    const auto cloud = bench::read_kitti_bin(path);
    std::vector<bench::Label> pt, rs;
    std::vector<float> co;
    const double pt_ms = median_ms([&] {pt = bench::passthrough_split(cloud, z_min, kZMax);});
    const double rs_ms = median_ms([&] {rs = bench::ransac_split(cloud, kMargin, kRansacIter, &co);});
    const std::string stem = std::filesystem::path(path).stem().string();
    write_ppm(std::string(argv[2]) + "/" + stem + ".ppm", *cloud, pt, rs);
    size_t both = 0;
    for (size_t i = 0; i < pt.size(); ++i) {both += pt[i] == bench::kGround && rs[i] == bench::kGround;}
    co.resize(4, 0.f);
    char line[768];
    std::snprintf(line, sizeof(line),
      "    {\"scan\": \"%s\", \"points\": %zu,\n"
      "     \"passthrough\": {\"ground\": %zu, \"kept\": %zu, \"above\": %zu, \"ms\": %.3f},\n"
      "     \"ransac\": {\"ground\": %zu, \"kept\": %zu, \"ms\": %.3f, \"plane_abcd\": [%.4f, %.4f, %.4f, %.4f]},\n"
      "     \"ground_both\": %zu}%s\n",
      stem.c_str(), cloud->size(),
      count(pt, bench::kGround), count(pt, bench::kKept), count(pt, bench::kAbove), pt_ms,
      count(rs, bench::kGround), count(rs, bench::kKept), rs_ms, co[0], co[1], co[2], co[3],
      both, k + 1 < argc ? "," : "");
    js << line;
  }
  js << "  ]\n}\n";
  return 0;
}
