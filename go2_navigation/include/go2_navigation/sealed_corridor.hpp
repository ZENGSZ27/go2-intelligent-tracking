#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace go2_navigation {

// Evidence only: false means "not proven", never "the route is free".
// Callers must separately establish a fresh scan in the travel frame and
// persistence across distinct acquisitions before using this as a V2 hold.
inline bool scanProvesSealedCorridor(const std::vector<float>& ranges,
                                    double first_angle, double increment,
                                    double range_min, double range_max,
                                    double approach_heading) {
  constexpr double pi = 3.14159265358979323846;
  constexpr double rad = pi / 180.;
  if (!std::isfinite(first_angle) || !std::isfinite(increment) ||
      !std::isfinite(range_min) || !std::isfinite(range_max) ||
      !std::isfinite(approach_heading) || increment == 0. ||
      std::abs(increment) > 2.01 * rad || range_min < 0. ||
      range_max <= range_min || ranges.empty()) return false;
  struct Ray { double a, r, x, y; };
  std::vector<Ray> rays;
  std::vector<double> fronts, left, right;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double a = std::remainder(first_angle + i * increment - approach_heading, 2. * pi);
    if (std::abs(a) > 85.01 * rad) continue;
    const double r = ranges[i];
    // Unknown or clipped reading anywhere across front or side witnesses
    // cannot certify closure. In particular never treat MAX_RANGE as a wall.
    if (!std::isfinite(r) || r <= range_min || r >= range_max) return false;
    const Ray ray{a, r, r * std::cos(a), r * std::sin(a)};
    rays.push_back(ray);
    if (std::abs(a) <= 6.01 * rad) fronts.push_back(ray.x);
    if (a >= 73. * rad) left.push_back(ray.y);
    if (a <= -73. * rad) right.push_back(-ray.y);
  }
  if (fronts.size() < 5 || left.size() < 5 || right.size() < 5) return false;
  std::sort(rays.begin(), rays.end(), [](const Ray& a, const Ray& b){return a.a < b.a;});
  if (rays.front().a > -83. * rad || rays.back().a < 83. * rad) return false;
  auto median = [](std::vector<double>& v) {
    auto mid = v.begin() + v.size()/2;
    std::nth_element(v.begin(), mid, v.end());
    return *mid;
  };
  const double x = median(fronts), yl = median(left), yr = median(right);
  if (x < .55 || x > 1.65 || yl < .4 || yr < .4 || yl + yr < 1.50) return false;
  int left_face = 0, right_face = 0, transverse = 0;
  for (std::size_t i = 0; i < rays.size(); ++i) {
    const Ray& p = rays[i];
    if (i && (p.a - rays[i-1].a > 2.02*rad ||
              std::hypot(p.x-rays[i-1].x, p.y-rays[i-1].y) > .15)) return false;
    // Match the *first* surface intersected by this ray, not merely any
    // coplanar point somewhere along it. A gap or a foreground person breaks
    // the contour and the complete wall -> barrier -> wall proof.
    const double front_dist = x / std::cos(p.a);
    const double side_dist = std::abs(std::sin(p.a)) < 1e-8 ? range_max + front_dist :
                             (p.a > 0. ? yl : yr) / std::abs(std::sin(p.a));
    if (std::abs(p.r - std::min(front_dist,side_dist)) > .09) return false;
    if (front_dist + .12 < side_dist) ++transverse;
    if (side_dist + .12 < front_dist) (p.a > 0. ? left_face : right_face)++;
  }
  return transverse >= 15 && left_face >= 6 && right_face >= 6;
}
}  // namespace go2_navigation