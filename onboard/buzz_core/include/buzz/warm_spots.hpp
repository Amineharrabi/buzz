// Finds what stands out in the thermal picture, in the pixels of a scan, so the station can put it on the map with the depth the scan
// already has. It says where something is clearly warmer than what is around it, and nothing about what that is.
#pragma once

#include <cstdint>
#include <vector>

#include "buzz/depth_rays.hpp"
#include "buzz/pose.hpp"
#include "buzz/scan_picker.hpp"

namespace buzz {

// (assumed) 80 x 60 pixels behind a lens like that of a FLIR Lepton 3. It sits next to the depth camera and looks the same way: the few
// millimetres between them do not matter. The simulated one in sim/sensors/thermal.py must see as much as this one.
struct ThermalCamera {
  int width{80};
  int height{60};
  double hfov{1.0};  // radians. Pixels are square, so it is 0.78 high
};

struct ThermalPicture {
  double time_s{-1e9};
  Quaternion attitude{};              // of the drone when the picture was taken
  int width{0};
  int height{0};
  std::vector<std::uint16_t> warmth;  // hundredths of a kelvin above 0 deg C, row by row
};

struct WarmConfig {
  ThermalCamera camera{};
  double stands_out_k{6.0};       // (assumed) more than the 4 K of a wall in the sun, less than the 9 K of the faintest thing to be found
  double colder_share{0.4};       // so much of the picture is colder than what counts as the surroundings, see surroundings() in warm_spots.cpp
  int grid{5};                    // the surroundings are measured at every n-th pixel in both directions, 192 of the 4800
  double most_apart_s{0.3};       // (assumed) between the two pictures. At 9 Hz they are usually less than 0.12 s apart
  double one_surface_m{0.6};      // (assumed) a pixel of the scan with depths further apart than this shows an edge, and what is behind it
  int most_runs{30};              // 120 bytes on top of the 1000 or so of a scan. Only the largest scans then no longer fit into one frame of the radio
};

class WarmSpots {
 public:
  explicit WarmSpots(const WarmConfig& config = {}, const ScanConfig& scan = {});

  // Runs of warm pixels in the scan, 4 bytes each: row, first column, count, kelvin above the surroundings at the warmest pixel. In reading
  // order. Empty as a rule, and if the thermal picture has the wrong size or was not taken at about the same time.
  // The camera is the one the scan was made from, and depth is its whole picture, as for make_rays. A pixel of the scan only keeps the nearest of
  // 4 depths, so at the edge of a hole in a wall the heat behind it would seem to be on the wall. With the depth such pixels are left out.
  std::vector<std::uint8_t> find(const ThermalPicture& picture, const Scan& scan, const DepthCamera& camera, const std::vector<float>& depth = {}) const;

 private:
  bool one_surface(const std::vector<float>& depth, const DepthCamera& camera, int row, int col) const;
  bool belongs(const ThermalPicture& picture, const Scan& scan) const;

  WarmConfig config_;
  ScanConfig scan_;
};

}  // namespace buzz
