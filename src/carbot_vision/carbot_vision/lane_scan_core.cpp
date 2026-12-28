// Equivalent to RoadLaneDetector._choose_points_python. One native call per frame.
// Kept inside the Python package so colcon's develop build links this source too.
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace py = pybind11;
struct Bound { double x; int age; };
using MaybeBound = std::optional<Bound>;
struct Row { MaybeBound left, right; };
struct Segment { int start, end; };  // exclusive end

class LaneScanner {
  // Scratch space is reused. Tracking state stays in Python so reset and tuning
  // have one canonical state and the reference implementation can be compared.
  std::vector<Segment> segments_;
  std::vector<Row> previous_, current_;
  static MaybeBound ReadBound(py::handle value) {
    if (value.is_none()) return {};
    const auto pair = py::cast<py::tuple>(value);
    return Bound{py::cast<double>(pair[0]), py::cast<int>(pair[1])};
  }
  static py::object WriteBound(const MaybeBound &value) {
    return value ? py::object(py::make_tuple(value->x, value->age)) : py::none();
  }
 public:
  py::tuple choose(const py::array_t<uint8_t, 0> &mask, int offset,
                   const py::dict &cfg, const py::dict &history,
                   py::object left_fit, py::object right_fit, py::object lane_width) {
    auto pixels = mask.unchecked<2>();  // respects row/column strides; no image copy
    const int height = static_cast<int>(pixels.shape(0));
    const int width = static_cast<int>(pixels.shape(1));
    const double min_width = width * py::cast<double>(cfg["min_lane_width_ratio"]);
    const double max_width = width * py::cast<double>(cfg["max_lane_width_ratio"]);
    const double expected = lane_width.is_none() || py::cast<double>(lane_width) == 0.0
      ? width * 0.52 : py::cast<double>(lane_width);
    const int min_segment = py::cast<int>(cfg["min_segment_width"]);
    const double min_row_width = py::cast<double>(cfg["min_row_lane_width_px"]);
    const int max_age = py::cast<int>(cfg["max_hold_frames"]);
    const bool has_history = !history.empty();
    const bool has_fits = !left_fit.is_none() && !right_fit.is_none();
    double lf[3]{}, rf[3]{};
    if (has_fits) {
      const auto left_array = py::array_t<double, py::array::forcecast>(left_fit);
      const auto right_array = py::array_t<double, py::array::forcecast>(right_fit);
      const auto l = left_array.unchecked<1>();
      const auto r = right_array.unchecked<1>();
      // NumPy fits have exactly three coefficients.
      if (l.shape(0) != 3 || r.shape(0) != 3) throw py::value_error("expected quadratic fits");
      for (int i = 0; i < 3; ++i) { lf[i] = l(i); rf[i] = r(i); }
    }
    previous_.assign(height, Row{});
    current_.assign(height, Row{});
    for (int y = height - 1; y >= 0; y -= 2) {
      const auto key = py::int_(y + offset);
      if (history.contains(key)) {
        auto pair = py::cast<py::tuple>(history[key]);
        previous_[y] = {ReadBound(pair[0]), ReadBound(pair[1])};
      }
    }
    {
      py::gil_scoped_release release;
      std::optional<double> running;
      for (int y = height - 1; y >= 0; y -= 2) {
        segments_.clear();
        int start = -1;
        for (int x = 0; x <= width; ++x) {
          const bool white = x < width && pixels(y, x) != 0;
          if (white && start < 0) start = x;
          if (!white && start >= 0) {
            if (x - start >= min_segment) segments_.push_back({start, x});
            start = -1;
          }
        }
        const Row &old = previous_[y];
        double anchor = width * 0.5;
        if (running) anchor = *running;
        else if (old.left && old.right) anchor = (old.left->x + old.right->x) * 0.5;
        else if (has_fits) {
          const double row = y + offset;
          anchor = (((lf[0] * row + lf[1]) * row + lf[2]) +
                    ((rf[0] * row + rf[1]) * row + rf[2])) * 0.5;
        }
        std::optional<double> left, right;
        if (!has_history) {
          double best = std::numeric_limits<double>::infinity();
          for (const auto &a : segments_) for (const auto &b : segments_) {
            const double l = a.end - 1, r = b.start;
            if (a.end > b.start || r - l < min_width || r - l > max_width) continue;
            const double score = std::abs((r - l) - expected) + 0.25 * std::abs((l + r) * 0.5 - anchor);
            if (score < best) { best = score; left = l; right = r; }
          }
        }
        if (has_history || (!left && !right)) {
          // Segments are ordered already: reverse for nearest left, forward for right.
          for (auto it = segments_.rbegin(); it != segments_.rend(); ++it) {
            const double x = it->end - 1;
            if (it->end <= anchor && (!has_history || !old.left || std::abs(x - old.left->x) <= width * 0.18)) {
              left = x; break;
            }
          }
          for (const auto &s : segments_) {
            const double x = s.start;
            if (s.start >= anchor && (!has_history || !old.right || std::abs(x - old.right->x) <= width * 0.18)) {
              right = x; break;
            }
          }
        }
        if (left && right && has_history && *right - *left < min_row_width) { left.reset(); right.reset(); }
        auto held = [max_age](const MaybeBound &old_value) -> MaybeBound {
          return old_value && old_value->age < max_age ? MaybeBound(Bound{old_value->x, old_value->age + 1}) : MaybeBound{};
        };
        Row value{left ? MaybeBound(Bound{*left, 0}) : held(old.left),
                  right ? MaybeBound(Bound{*right, 0}) : held(old.right)};
        if (has_history && value.left && value.right && value.right->x - value.left->x < min_row_width)
          value = {held(old.left), held(old.right)};
        current_[y] = value;
        if (value.left && value.right) running = (value.left->x + value.right->x) * 0.5;
        else if (value.left) running = value.left->x + expected * 0.5;
        else if (value.right) running = value.right->x - expected * 0.5;
      }
    }
    py::list left_points, right_points;
    py::dict result;
    for (int y = height - 1; y >= 0; y -= 2) {
      const auto &row = current_[y];
      if (row.left || row.right)
        result[py::int_(y + offset)] = py::make_tuple(WriteBound(row.left), WriteBound(row.right));
      if (row.left && row.left->age == 0) left_points.append(py::make_tuple(y + offset, row.left->x));
      if (row.right && row.right->age == 0) right_points.append(py::make_tuple(y + offset, row.right->x));
    }
    return py::make_tuple(left_points, right_points, result);
  }
};

PYBIND11_MODULE(_lane_scan_core, m) {
  py::class_<LaneScanner>(m, "LaneScanner").def(py::init<>()).def("choose", &LaneScanner::choose);
}
