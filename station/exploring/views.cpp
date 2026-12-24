// The slow part of exploration: how far every place is through known free space, and how much unseen space each shows.
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>
#include <vector>

namespace py = pybind11;
using State = py::array_t<std::uint8_t, py::array::c_style | py::array::forcecast>;
using Weight = py::array_t<float, py::array::c_style | py::array::forcecast>;
using Weariness = py::array_t<std::uint8_t, py::array::c_style>;
using Index = std::array<int, 3>;

namespace {

constexpr std::uint8_t kFree = 1, kSolid = 2;  // as in station/mapping/mapper.py
constexpr float kFar = std::numeric_limits<float>::infinity();
constexpr int kHeadings = 24;
constexpr double kPi = 3.14159265358979;

struct Grid {
  const std::uint8_t* cells;
  int nx, ny, nz;
  bool inside(int x, int y, int z) const { return x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz; }
  std::size_t at(int x, int y, int z) const {
    return (static_cast<std::size_t>(x) * static_cast<std::size_t>(ny) + static_cast<std::size_t>(y)) * static_cast<std::size_t>(nz) + static_cast<std::size_t>(z);
  }
  std::size_t size() const { return static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny) * static_cast<std::size_t>(nz); }
};

Grid grid_of(const State& state) {
  if (state.ndim() != 3) throw std::invalid_argument("the map must have three dimensions");
  return {state.data(), static_cast<int>(state.shape(0)), static_cast<int>(state.shape(1)), static_cast<int>(state.shape(2))};
}

// Cells the drone's centre must keep out of, because something solid is closer than this many cells.
std::vector<std::uint8_t> too_close(const Grid& g, double cells) {
  std::vector<Index> ball;
  const int r = static_cast<int>(cells);
  for (int x = -r; x <= r; ++x)
    for (int y = -r; y <= r; ++y)
      for (int z = -r; z <= r; ++z)
        if (x * x + y * y + z * z <= cells * cells) ball.push_back({x, y, z});
  std::vector<std::uint8_t> out(g.size(), 0);
  for (int x = 0; x < g.nx; ++x)
    for (int y = 0; y < g.ny; ++y)
      for (int z = 0; z < g.nz; ++z) {
        if (g.cells[g.at(x, y, z)] != kSolid) continue;
        for (const auto& b : ball)
          if (g.inside(x + b[0], y + b[1], z + b[2])) out[g.at(x + b[0], y + b[1], z + b[2])] = 1;
      }
  return out;
}

// Cells with nothing but free space for this far below them. The sensor that looks down is blind there.
std::vector<std::uint8_t> high_up(const Grid& g, int cells) {
  std::vector<std::uint8_t> out(g.size(), 0);
  for (int x = 0; x < g.nx; ++x)
    for (int y = 0; y < g.ny; ++y) {
      int free = 0;
      for (int z = 0; z < g.nz; ++z) {
        const auto i = g.at(x, y, z);
        out[i] = free >= cells;
        free = g.cells[i] == kFree ? free + 1 : 0;
      }
    }
  return out;
}

// Length of the shortest way from a cell to every other one, in cells, through space that was seen to be free.
// Flying where the floor is out of reach counts several times. A start close to a wall may be left.
std::vector<float> ways(const Grid& g, const std::vector<std::uint8_t>& blocked, const std::vector<std::uint8_t>& high, const Index& from, float high_cost) {
  std::vector<float> cost(g.size(), kFar);
  if (!g.inside(from[0], from[1], from[2])) return cost;
  constexpr int kEscape = 4;
  struct Open {
    float cost;
    int x, y, z;
    bool operator<(const Open& other) const { return cost > other.cost; }
  };
  std::priority_queue<Open> open;
  cost[g.at(from[0], from[1], from[2])] = 0.0F;
  open.push({0.0F, from[0], from[1], from[2]});
  while (!open.empty()) {
    const Open here = open.top();
    open.pop();
    if (here.cost > cost[g.at(here.x, here.y, here.z)]) continue;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
          const int n = dx * dx + dy * dy + dz * dz;
          const int x = here.x + dx, y = here.y + dy, z = here.z + dz;
          if (n == 0 || !g.inside(x, y, z)) continue;
          const auto i = g.at(x, y, z);
          const bool escaping = std::abs(x - from[0]) <= kEscape && std::abs(y - from[1]) <= kEscape && std::abs(z - from[2]) <= kEscape;
          if (g.cells[i] != kFree || (blocked[i] && !escaping)) continue;
          const float next = here.cost + std::sqrt(static_cast<float>(n)) * (high[i] ? high_cost : 1.0F);
          if (next < cost[i]) {
            cost[i] = next;
            open.push({next, x, y, z});
          }
        }
  }
  return cost;
}

struct Eye {
  double range;          // cells
  double beyond;         // cells of unseen space that count along one ray. What lies further behind is anybody's guess
  double half_height;    // radians up and down
};

// Unseen volume in cells, for each of 24 headings, that the camera would look into from here.
std::array<double, kHeadings> unseen(const Grid& g, const std::uint8_t* tired, const float* weight, const Index& at, const Eye& eye) {
  constexpr int kSlopes = 7;
  std::array<double, kHeadings> out{};
  for (int h = 0; h < kHeadings; ++h) {
    const double yaw = 2 * kPi * h / kHeadings;
    for (int s = 0; s < kSlopes; ++s) {
      const double pitch = eye.half_height * (2.0 * (s + 0.5) / kSlopes - 1.0);
      const double dx = std::cos(pitch) * std::cos(yaw), dy = std::cos(pitch) * std::sin(yaw), dz = std::sin(pitch);
      const double cone = 2 * kPi / kHeadings * 2.0 * eye.half_height / kSlopes * std::cos(pitch);
      double met = 0.0;
      for (double r = 1.0; r < eye.range && met < eye.beyond; r += 1.0) {
        const int x = static_cast<int>(std::floor(at[0] + 0.5 + dx * r)), y = static_cast<int>(std::floor(at[1] + 0.5 + dy * r));
        const int z = static_cast<int>(std::floor(at[2] + 0.5 + dz * r));
        if (!g.inside(x, y, z)) break;
        const auto i = g.at(x, y, z);
        if (g.cells[i] == kSolid) break;
        if (g.cells[i] == kFree) continue;
        met += 1.0;
        out[static_cast<std::size_t>(h)] += cone * r * r * (1.0 - tired[i] / 255.0) * weight[static_cast<std::size_t>(x) * static_cast<std::size_t>(g.ny) + static_cast<std::size_t>(y)];
      }
    }
  }
  return out;
}

// The drone looked from this place in this direction, and what is still unseen there will probably stay so: dark or
// slanted surfaces return nothing. Such space counts less every time, and all the less the closer the drone was.
void look(const State& state, Weariness& tired, const std::array<double, 3>& eye, double yaw, double half_width, double half_height, double range, double amount) {
  const Grid g = grid_of(state);
  if (tired.ndim() != 3 || tired.shape(0) != g.nx || tired.shape(1) != g.ny || tired.shape(2) != g.nz) throw std::invalid_argument("both must cover the same cells");
  std::uint8_t* const out = tired.mutable_data();
  const py::gil_scoped_release others_may_run;
  const double apart = 0.8 / range;  // radians between rays, less than a cell at full range
  std::vector<std::pair<std::size_t, std::uint8_t>> met;
  for (double pitch = -half_height; pitch <= half_height; pitch += apart)
    for (double side = -half_width; side <= half_width; side += apart) {
      const double dx = std::cos(pitch) * std::cos(yaw + side), dy = std::cos(pitch) * std::sin(yaw + side), dz = std::sin(pitch);
      for (double r = 0.0; r < range; r += 0.8) {
        const int x = static_cast<int>(std::floor(eye[0] + dx * r)), y = static_cast<int>(std::floor(eye[1] + dy * r)), z = static_cast<int>(std::floor(eye[2] + dz * r));
        if (!g.inside(x, y, z)) break;
        const auto i = g.at(x, y, z);
        if (g.cells[i] == kSolid) break;
        if (g.cells[i] != kFree) met.emplace_back(i, static_cast<std::uint8_t>(255.0 * amount * (1.0 - r / range)));
      }
    }
  std::sort(met.begin(), met.end());
  for (std::size_t k = 0; k < met.size(); ++k)
    if (k + 1 == met.size() || met[k + 1].first != met[k].first)  // once per cell, by the closest ray
      out[met[k].first] = static_cast<std::uint8_t>(std::min(255, out[met[k].first] + met[k].second));
}

// One row per viewpoint that can be reached and shows at least `least` cells of unseen space:
// x, y, z, heading in radians, gain, way from the drone, way from there back home. All lengths in cells.
py::array_t<double> find_views(const State& state, const State& tired, const Weight& weight, const Index& drone, const Index& home, double clearance, double range,
                               double beyond, double half_width, double half_height, double least, const Index& spacing, int reach_down, double high_cost) {
  const Grid g = grid_of(state);
  if (weight.ndim() != 2 || weight.shape(0) != g.nx || weight.shape(1) != g.ny) throw std::invalid_argument("weight must cover the map's columns");
  if (tired.size() != state.size()) throw std::invalid_argument("both must cover the same cells");
  std::vector<double> rows;
  {
    const std::uint8_t* tired_cells = tired.data();
    const float* weights = weight.data();
    const py::gil_scoped_release others_may_run;
    const auto blocked = too_close(g, clearance);
    const auto high = high_up(g, reach_down);
    const auto way = ways(g, blocked, high, drone, static_cast<float>(high_cost));
    const auto back = ways(g, blocked, high, home, static_cast<float>(high_cost));
    const Eye eye{range, beyond, half_height};
    const int half = std::max(0, static_cast<int>(std::floor(half_width / (2 * kPi / kHeadings))));
    for (int x = spacing[0] / 2; x < g.nx; x += spacing[0])
      for (int y = spacing[1] / 2; y < g.ny; y += spacing[1])
        for (int z = spacing[2] / 2; z < g.nz; z += spacing[2]) {
          const auto i = g.at(x, y, z);
          if (blocked[i] || high[i] || way[i] == kFar) continue;
          const auto seen = unseen(g, tired_cells, weights, {x, y, z}, eye);
          int best = 0;
          double most = -1.0;
          for (int h = 0; h < kHeadings; ++h) {
            double sum = 0.0;
            for (int k = -half; k <= half; ++k) sum += seen[static_cast<std::size_t>((h + k + kHeadings) % kHeadings)];
            if (sum > most) {
              most = sum;
              best = h;
            }
          }
          if (most < least) continue;
          for (const double v : {static_cast<double>(x), static_cast<double>(y), static_cast<double>(z), 2 * kPi * best / kHeadings, most,
                                 static_cast<double>(way[i]), static_cast<double>(back[i])}) rows.push_back(v);
        }
  }
  py::array_t<double> out({static_cast<py::ssize_t>(rows.size() / 7), static_cast<py::ssize_t>(7)});
  std::copy(rows.begin(), rows.end(), out.mutable_data());
  return out;
}

}  // namespace

PYBIND11_MODULE(buzz_views, m) {
  m.doc() = "Finds places from which the drone would see something new";
  m.def("find_views", &find_views, py::arg("state"), py::arg("tired"), py::arg("weight"), py::arg("drone"), py::arg("home"), py::arg("clearance"), py::arg("range"),
        py::arg("beyond"), py::arg("half_width"), py::arg("half_height"), py::arg("least"), py::arg("spacing"), py::arg("reach_down"), py::arg("high_cost"));
  m.def("look", &look, py::arg("state"), py::arg("tired").noconvert(), py::arg("eye"), py::arg("yaw"), py::arg("half_width"), py::arg("half_height"),
        py::arg("range"), py::arg("amount"));
}
