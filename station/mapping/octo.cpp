// OctoMap (BSD) for Python: put depth points in, get back only the cells that changed.
#include <octomap/octomap.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace py = pybind11;
using Points = py::array_t<float, py::array::c_style | py::array::forcecast>;

namespace {

class OctoMap {
 public:
  OctoMap(double resolution, double hit, double miss, double least, double most) : tree_(resolution) {
    tree_.setProbHit(hit);
    tree_.setProbMiss(miss);
    tree_.setClampingThresMin(least);
    tree_.setClampingThresMax(most);
    tree_.enableChangeDetection(true);
  }

  // Rays from one origin. Those in `hits` end at something solid, those in `clear` only prove the way is free.
  // Returns one row per changed cell: x, y, z counted in cells from the map's origin, and 1 if solid or 0 if free.
  py::array_t<std::int32_t> insert(const std::array<double, 3>& origin, const Points& hits, const Points& clear) {
    const octomap::point3d from(static_cast<float>(origin[0]), static_cast<float>(origin[1]), static_cast<float>(origin[2]));
    octomap::KeySet solid, free;
    walk(from, hits, &solid, free);
    walk(from, clear, nullptr, free);
    for (const auto& key : solid) free.erase(key);
    for (const auto& key : free) tree_.updateNode(key, false, true);
    for (const auto& key : solid) tree_.updateNode(key, true, true);
    tree_.updateInnerOccupancy();
    return take_changes();
  }

  std::size_t memory_bytes() const { return tree_.memoryUsage(); }
  bool save(const std::string& path) { return tree_.writeBinary(path); }

 private:
  void walk(const octomap::point3d& from, const Points& ends, octomap::KeySet* solid, octomap::KeySet& free) {
    if (ends.size() == 0) return;
    if (ends.ndim() != 2 || ends.shape(1) != 3) throw std::invalid_argument("points must have the shape (n, 3)");
    const auto p = ends.unchecked<2>();
    for (py::ssize_t i = 0; i < p.shape(0); ++i) {
      const octomap::point3d to(p(i, 0), p(i, 1), p(i, 2));
      octomap::OcTreeKey key;
      if (!tree_.coordToKeyChecked(to, key)) continue;
      if (solid != nullptr) solid->insert(key);
      if (tree_.computeRayKeys(from, to, ray_)) free.insert(ray_.begin(), ray_.end());
    }
  }

  py::array_t<std::int32_t> take_changes() {
    std::vector<std::int32_t> rows;
    const int zero = 1 << 15;  // OctoMap's key for the cell that starts at 0
    for (auto it = tree_.changedKeysBegin(); it != tree_.changedKeysEnd(); ++it) {
      const auto* node = tree_.search(it->first);
      if (node == nullptr) continue;
      for (int axis = 0; axis < 3; ++axis) rows.push_back(static_cast<int>(it->first[static_cast<unsigned>(axis)]) - zero);
      rows.push_back(tree_.isNodeOccupied(node) ? 1 : 0);
    }
    tree_.resetChangeDetection();
    py::array_t<std::int32_t> out({static_cast<py::ssize_t>(rows.size() / 4), static_cast<py::ssize_t>(4)});
    std::copy(rows.begin(), rows.end(), out.mutable_data());
    return out;
  }

  octomap::OcTree tree_;
  octomap::KeyRay ray_;
};

}  // namespace

PYBIND11_MODULE(buzz_octomap, m) {
  m.doc() = "OctoMap with change reports";
  py::class_<OctoMap>(m, "OctoMap")
      .def(py::init<double, double, double, double, double>(), py::arg("resolution"), py::arg("hit") = 0.7, py::arg("miss") = 0.4,
           py::arg("least") = 0.12, py::arg("most") = 0.97)
      .def("insert", &OctoMap::insert, py::arg("origin"), py::arg("hits"), py::arg("clear"))
      .def("memory_bytes", &OctoMap::memory_bytes)
      .def("save", &OctoMap::save, py::arg("path"));
}
