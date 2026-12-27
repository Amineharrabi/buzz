// For the fast tier: the drone's real pilot (onboard/buzz_core) and a quick ray-caster, callable from Python.
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "buzz/depth_rays.hpp"
#include "buzz/navigator.hpp"
#include "buzz/outbox.hpp"
#include "buzz/scan_picker.hpp"

namespace py = pybind11;
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;
using Picture = py::array_t<float, py::array::c_style | py::array::forcecast>;
using Three = std::array<double, 3>;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

// Oriented boxes, as in sim/sensors/raycast.py. kind: 0 opaque, 1 glass, 2 mirror.
class Boxes {
 public:
  Boxes(const Array& centre, const Array& half, const Array& axes, const std::vector<int>& kind) : kind_(kind) {
    const auto n = static_cast<std::size_t>(centre.shape(0));
    if (static_cast<std::size_t>(half.shape(0)) != n || static_cast<std::size_t>(axes.shape(0)) != n || kind.size() != n) throw std::invalid_argument("one row per box");
    const auto c = centre.unchecked<2>(), h = half.unchecked<2>();
    const auto a = axes.unchecked<3>();
    for (py::ssize_t i = 0; i < centre.shape(0); ++i) {
      Box b{};
      for (py::ssize_t k = 0; k < 3; ++k) {
        b.centre[static_cast<std::size_t>(k)] = c(i, k);
        b.half[static_cast<std::size_t>(k)] = h(i, k);
        for (py::ssize_t j = 0; j < 3; ++j) b.axes[static_cast<std::size_t>(k * 3 + j)] = a(i, k, j);
      }
      b.radius = std::sqrt(h(i, 0) * h(i, 0) + h(i, 1) * h(i, 1) + h(i, 2) * h(i, 2));
      boxes_.push_back(b);
    }
  }

  void add(const Three& centre, const Three& half) {
    Box b{};
    b.centre = centre;
    b.half = half;
    b.axes = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    b.radius = std::sqrt(half[0] * half[0] + half[1] * half[1] + half[2] * half[2]);
    boxes_.push_back(b);
    kind_.push_back(0);
  }

  // What an ideal infrared sensor reports along each unit ray: sees through glass unless it looks straight at it, and
  // sees in a mirror what the mirror shows.
  py::array_t<double> ranges(const Three& origin, const Array& rays, double most, double glass_angle) const {
    const auto d = rays.unchecked<2>();
    py::array_t<double> out(rays.shape(0));
    auto r = out.mutable_unchecked<1>();
    const py::gil_scoped_release others_may_run;
    const auto near = close_to(origin, most);
    for (py::ssize_t i = 0; i < d.shape(0); ++i) {
      const Three ray{d(i, 0), d(i, 1), d(i, 2)};
      r(i) = one(origin, ray, most, near, std::cos(glass_angle), true);
    }
    return out;
  }

  // Distance from a point to the nearest surface, 0 inside.
  double distance(const Three& p) const {
    double best = kInf;
    for (const auto& b : boxes_) {
      const Three rel{p[0] - b.centre[0], p[1] - b.centre[1], p[2] - b.centre[2]};
      double sum = 0.0;
      for (std::size_t j = 0; j < 3; ++j) {
        const double along = std::abs(rel[0] * b.axes[j] + rel[1] * b.axes[3 + j] + rel[2] * b.axes[6 + j]) - b.half[j];
        if (along > 0.0) sum += along * along;
      }
      best = std::min(best, sum);
    }
    return std::sqrt(best);
  }

 private:
  struct Box {
    Three centre, half;
    std::array<double, 9> axes;  // columns are the box's own axes
    double radius;
  };
  struct Hit {
    double distance{kInf};
    Three normal{};
  };

  std::vector<std::size_t> close_to(const Three& p, double most) const {
    std::vector<std::size_t> out;
    for (std::size_t i = 0; i < boxes_.size(); ++i) {
      const auto& b = boxes_[i];
      if (std::hypot(p[0] - b.centre[0], p[1] - b.centre[1], p[2] - b.centre[2]) - b.radius <= most) out.push_back(i);
    }
    return out;
  }

  static Hit meet(const Box& b, const Three& o, const Three& d) {
    const Three rel{o[0] - b.centre[0], o[1] - b.centre[1], o[2] - b.centre[2]};
    double first = -kInf, last = kInf;
    std::size_t face = 0;
    double side = 0.0;
    for (std::size_t j = 0; j < 3; ++j) {
      const double s = rel[0] * b.axes[j] + rel[1] * b.axes[3 + j] + rel[2] * b.axes[6 + j];
      double a = d[0] * b.axes[j] + d[1] * b.axes[3 + j] + d[2] * b.axes[6 + j];
      if (std::abs(a) < 1e-12) a = 1e-12;
      const double t0 = (-b.half[j] - s) / a, t1 = (b.half[j] - s) / a;
      const double enter = std::min(t0, t1), leave = std::max(t0, t1);
      if (enter > first) {
        first = enter;
        face = j;
        side = a > 0 ? -1.0 : 1.0;
      }
      last = std::min(last, leave);
      if (first > last) return {};
    }
    if (first <= 1e-6) return {};
    return {first, {b.axes[face] * side, b.axes[3 + face] * side, b.axes[6 + face] * side}};
  }

  double one(const Three& o, const Three& d, double most, const std::vector<std::size_t>& near, double straight, bool mirrors) const {
    double solid = kInf, glass = kInf;
    Hit mirror;
    for (const auto i : near) {
      const auto& b = boxes_[i];
      const Three to{b.centre[0] - o[0], b.centre[1] - o[1], b.centre[2] - o[2]};
      const double along = to[0] * d[0] + to[1] * d[1] + to[2] * d[2];
      if (along + b.radius < 0.0 || to[0] * to[0] + to[1] * to[1] + to[2] * to[2] - along * along > b.radius * b.radius) continue;
      const Hit hit = meet(b, o, d);
      if (hit.distance > most) continue;
      if (kind_[i] == 1) {
        if (-(d[0] * hit.normal[0] + d[1] * hit.normal[1] + d[2] * hit.normal[2]) >= straight) glass = std::min(glass, hit.distance);
      } else if (kind_[i] == 2 && hit.distance < mirror.distance) {
        mirror = hit;
      } else {
        solid = std::min(solid, hit.distance);
      }
    }
    if (mirror.distance <= solid) {
      const double into = 2.0 * (d[0] * mirror.normal[0] + d[1] * mirror.normal[1] + d[2] * mirror.normal[2]);
      const Three back{d[0] - into * mirror.normal[0], d[1] - into * mirror.normal[1], d[2] - into * mirror.normal[2]};
      const Three spot{o[0] + d[0] * mirror.distance + mirror.normal[0] * 1e-3, o[1] + d[1] * mirror.distance + mirror.normal[1] * 1e-3,
                       o[2] + d[2] * mirror.distance + mirror.normal[2] * 1e-3};
      solid = mirrors ? mirror.distance + one(spot, back, most - mirror.distance, close_to(spot, most - mirror.distance), 2.0, false) : mirror.distance;
    }
    return std::min(solid, glass);
  }

  std::vector<Box> boxes_;
  std::vector<int> kind_;
};

buzz::Vec3 vec(const Three& v) { return {v[0], v[1], v[2]}; }
Three three(const buzz::Vec3& v) { return {v.x, v.y, v.z}; }

// The part of onboard/buzz_onboard/src/pilot_node.cpp that is not about moving messages.
class Pilot {
 public:
  // The real pilot is called 65 times a second, this one steps_per_s times. The path search gets as much done.
  // dock_height: of the dock it starts from, above the floor. 0 if it starts on the floor.
  // drone_width, battery_j, hover_w: all settings are for the 10 cm drone. A wider one keeps so much more distance, and its dock sits further from the chest.
  Pilot(int width, int height, double hfov, double range, double steps_per_s, double dock_height, double drone_width, double battery_j, double hover_w)
      : navigator_(config(steps_per_s, dock_height, drone_width, battery_j, hover_w), map(drone_width)) {
    camera_.width = width;
    camera_.height = height;
    camera_.hfov = hfov;
    camera_.max_range = range;
  }

  // A depth picture. Returns the scan to send to the station, how far the position may have drifted and where that is on the
  // drone's own map, or None if this one is not worth sending.
  py::object see(double time_s, const Picture& depth, const Three& position, double yaw, bool share, int trust) {
    depth_.assign(depth.data(), depth.data() + depth.size());
    const buzz::Pose pose{vec(position), buzz::from_yaw(yaw)};
    std::optional<buzz::Scan> scan;
    {
      const py::gil_scoped_release others_may_run;
      const auto seen = buzz::make_rays(camera_, depth_, pose);
      navigator_.see(seen.origin, seen.rays, seen.dusty);
      if (share) scan = scans_.offer(time_s, pose, camera_, depth_, seen.dusty, static_cast<buzz::Trust>(trust));
    }
    if (!scan) return py::none();
    return py::make_tuple(scan->seq, py::bytes(reinterpret_cast<const char*>(scan->depth.data()), scan->depth.size()), scan->drift_m,
                          three(navigator_.fix().to_map(pose.position)));
  }

  // One control step. Returns the reference to fly to: position, velocity, yaw.
  std::tuple<Three, Three, double> update(double time_s, const Three& position, const Three& velocity, double yaw, int trust, bool flow_works, bool on_ground) {
    buzz::VehicleState s;
    s.time_s = time_s;
    s.position = vec(position);
    s.velocity = vec(velocity);
    s.yaw = yaw;
    s.estimate_valid = true;
    s.flow_works = flow_works;
    s.landed = on_ground;
    s.armed = armed_;
    s.offboard = offboard_;
    const py::gil_scoped_release others_may_run;
    command_ = navigator_.update(s, static_cast<buzz::Trust>(trust));
    offboard_ = offboard_ || command_.request_offboard;
    armed_ = armed_ || command_.request_arm;
    if ((command_.request_land && on_ground) || command_.request_stop) armed_ = false;
    return {three(command_.reference.position), three(command_.reference.velocity), command_.reference.yaw};
  }

  static double wider(double drone_width) { return (drone_width - 0.10) / 2.0; }
  static buzz::MapConfig map(double drone_width) {
    buzz::MapConfig c;
    c.hard_radius += wider(drone_width);
    c.soft_radius += wider(drone_width);
    return c;
  }
  static buzz::NavConfig config(double steps_per_s, double dock_height, double drone_width, double battery_j, double hover_w) {
    buzz::NavConfig c;
    c.energy.capacity_j = battery_j;
    c.energy.assumed_power_w = hover_w;
    c.meeting.body_radius_m += wider(drone_width);
    for (auto& marker : c.docking.estimate.markers) marker.place.x -= wider(drone_width);
    c.dock_height_m = dock_height;
    c.search_per_step = static_cast<int>(c.search_per_step * 65.0 / steps_per_s);
    return c;
  }

  buzz::Navigator navigator_;
  buzz::NavCommand command_{};
  bool armed_{false}, offboard_{false};

 private:
  buzz::DepthCamera camera_{};
  buzz::ScanPicker scans_{};
  std::vector<float> depth_;
};

}  // namespace

PYBIND11_MODULE(buzz_fast, m) {
  m.doc() = "The drone's pilot and a ray-caster for the fast tier";
  py::class_<Boxes>(m, "Boxes")
      .def(py::init<const Array&, const Array&, const Array&, const std::vector<int>&>(), py::arg("centre"), py::arg("half"), py::arg("axes"), py::arg("kind"))
      .def("add", &Boxes::add, py::arg("centre"), py::arg("half"))
      .def("ranges", &Boxes::ranges, py::arg("origin"), py::arg("rays"), py::arg("most"), py::arg("glass_angle"))
      .def("distance", &Boxes::distance, py::arg("point"));
  py::class_<buzz::Outbox>(m, "Outbox")
      .def(py::init([](std::uint32_t own_start) { return buzz::Outbox(own_start); }), py::arg("own_start"))
      .def("add_scan", [](buzz::Outbox& o, const py::bytes& packet) { o.add_scan(packet); }, py::arg("packet"))
      .def("set_status", [](buzz::Outbox& o, const py::bytes& packet) { o.set_status(packet); }, py::arg("packet"))
      .def("on_have", [](buzz::Outbox& o, double t, std::uint32_t next, std::uint64_t beyond, std::uint32_t station, std::uint32_t drone, std::uint32_t picture) {
        return o.on_have(t, {next, beyond, station, drone, picture});
      }, py::arg("time_s"), py::arg("next"), py::arg("beyond"), py::arg("station"), py::arg("drone"), py::arg("picture") = 0)
      .def("wants_picture", &buzz::Outbox::wants_picture, py::arg("time_s"))
      .def("set_picture", [](buzz::Outbox& o, std::uint32_t number, const std::vector<py::bytes>& packets, double t) {
        o.set_picture(number, {packets.begin(), packets.end()}, t);
      }, py::arg("number"), py::arg("packets"), py::arg("time_s"))
      .def("next_packet", [](buzz::Outbox& o, double t) -> std::optional<py::bytes> {
        const std::string* packet = o.next_packet(t);
        return packet == nullptr ? std::nullopt : std::optional<py::bytes>(py::bytes(*packet));
      }, py::arg("time_s"))
      .def_property_readonly("goodbye_s", &buzz::Outbox::goodbye_s)
      .def_property_readonly("missing", &buzz::Outbox::missing);
  py::class_<Pilot>(m, "Pilot")
      .def(py::init<int, int, double, double, double, double, double, double, double>(), py::arg("width"), py::arg("height"), py::arg("hfov"), py::arg("range"), py::arg("steps_per_s"),
           py::arg("dock_height") = 0.0, py::arg("drone_width") = 0.10, py::arg("battery_j") = 12600.0, py::arg("hover_w") = 27.0)
      .def("see", &Pilot::see, py::arg("time_s"), py::arg("depth"), py::arg("position"), py::arg("yaw"), py::arg("share"), py::arg("trust"))
      .def("update", &Pilot::update, py::arg("time_s"), py::arg("position"), py::arg("velocity"), py::arg("yaw"), py::arg("trust"), py::arg("flow_works"), py::arg("on_ground"))
      .def("launch", [](Pilot& p) { return p.navigator_.launch(); })
      .def("fly_to", [](Pilot& p, const Three& goal, std::optional<double> yaw) { return p.navigator_.fly_to(vec(goal), yaw); }, py::arg("goal"), py::arg("yaw") = py::none())
      .def("go_home", [](Pilot& p) { return p.navigator_.go_home(); })
      .def("resume", [](Pilot& p) { return p.navigator_.resume(); })
      .def("land", [](Pilot& p) { return p.navigator_.land(); })
      .def("hear_station", [](Pilot& p, double t) { p.navigator_.hear_station(t); })
      .def("see_operator", [](Pilot& p, double t, const Three& place, double yaw, const Three& velocity, double sigma_m, bool standing) {
        p.navigator_.see_operator({t, vec(place), yaw, vec(velocity), sigma_m, standing});
      }, py::arg("time_s"), py::arg("place"), py::arg("yaw"), py::arg("velocity"), py::arg("sigma_m"), py::arg("standing"))
      .def("see_step", [](Pilot& p, std::uint32_t number, const Three& place) { return p.navigator_.see_step(number, vec(place)); }, py::arg("number"), py::arg("place"))
      // A marker of the dock. The drone was at position, with that yaw, when the picture was taken.
      .def("see_marker", [](Pilot& p, double t, int id, const Three& seen, double facing, const Three& position, double yaw) {
        buzz::VehicleState s;
        s.time_s = t;
        s.position = vec(position);
        s.yaw = yaw;
        s.estimate_valid = true;
        p.navigator_.see_marker({t, id, vec(seen), buzz::from_yaw(facing)}, s);
      }, py::arg("time_s"), py::arg("id"), py::arg("seen"), py::arg("facing"), py::arg("position"), py::arg("yaw"))
      .def("see_battery", [](Pilot& p, double t, double watts, double charge) { p.navigator_.see_battery(t, watts, charge); })
      .def("see_brightness", [](Pilot& p, double b) { p.navigator_.see_brightness(b); })
      .def_property_readonly("phase", [](const Pilot& p) { return std::string(buzz::to_string(p.navigator_.phase())); })
      .def_property_readonly("goal_result", [](const Pilot& p) { return std::string(buzz::to_string(p.navigator_.goal_result())); })
      .def_property_readonly("home_cause", [](const Pilot& p) { return std::string(buzz::to_string(p.navigator_.home_cause())); })
      .def_property_readonly("reason", [](const Pilot& p) { return std::string(p.command_.reason); })
      .def_property_readonly("landing", [](const Pilot& p) { return p.command_.request_land; })
      .def_property_readonly("flying", [](const Pilot& p) { return p.armed_ && p.command_.stream_setpoint; })
      .def_property_readonly("next_step", [](const Pilot& p) { return p.navigator_.next_step(); })
      .def_property_readonly("docked", [](const Pilot& p) { return p.navigator_.docked(); })
      .def_property_readonly("dock_phase", [](const Pilot& p) { return std::string(buzz::to_string(p.navigator_.dock_phase())); })
      .def_property_readonly("dock_tries", [](const Pilot& p) { return p.navigator_.docking().tries(); })
      .def_property_readonly("dock_reason", [](const Pilot& p) { return std::string(p.navigator_.docking().reason()); })
      .def_property_readonly("lamp", [](const Pilot& p) { return p.command_.lamp; })
      .def_property_readonly("way_home_m", [](const Pilot& p) { return p.navigator_.way_home_m(); })
      .def_property_readonly("seconds_left", [](const Pilot& p) { return p.navigator_.seconds_left(); })
      .def_property_readonly("charge", [](const Pilot& p) { return p.navigator_.charge(); })
      .def_property_readonly("bumps", [](const Pilot& p) { return p.navigator_.bumps(); })
      .def_property_readonly("on_trail", [](const Pilot& p) { return p.navigator_.on_trail(); })
      .def_property_readonly("last_search", [](const Pilot& p) { return std::string(buzz::to_string(p.navigator_.last_search())); })
      .def_property_readonly("cells_searched", [](const Pilot& p) { return p.navigator_.cells_searched(); })
      .def_property_readonly("panes", [](const Pilot& p) { return p.navigator_.panes(); })
      .def_property_readonly("path", [](const Pilot& p) {
        std::vector<Three> out;
        for (const auto& v : p.navigator_.path()) out.push_back(three(v));
        return out;
      })
      .def("placed", [](const Pilot& p, const Three& at) { return three(p.navigator_.fix().to_map(vec(at))); }, py::arg("position"))  // where the drone thinks it is on its map
      .def("cell", [](const Pilot& p, const Three& at) {  // 0 unseen, 1 free, 2 too close to something, 3 solid
        const auto& map = p.navigator_.map();
        const auto c = map.cell(vec(at));
        return !map.inside(c) ? -1 : map.occupied(c) ? 3 : map.blocked(c) ? 2 : map.known(c) ? 1 : 0;
      }, py::arg("place"));
}
