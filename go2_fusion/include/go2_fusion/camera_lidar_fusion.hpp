#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Dense>

#include "go2_fusion/lidar_processing.hpp"

namespace go2_fusion {

struct CameraIntrinsics {
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  int width{0};
  int height{0};

  bool isValid() const {
    return fx > 1e-6 && fy > 1e-6 && width > 0 && height > 0 &&
           std::isfinite(cx) && std::isfinite(cy);
  }
};

struct RigidTransform3D {
  Eigen::Matrix3d R{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t{Eigen::Vector3d::Zero()};

  Eigen::Vector3d transformPoint(const Eigen::Vector3d& p) const {
    return R * p + t;
  }

  Eigen::Vector3d transformDirection(const Eigen::Vector3d& d) const {
    return R * d;
  }
};

struct FusionConfig {
  double min_cam_depth_m{0.25};
  double max_cam_depth_m{15.0};
  double min_target_z_m{0.08};
  double max_target_z_m{2.20};

  double roi_width_ratio{0.60};
  double roi_height_ratio{0.70};
  double roi_vertical_bias{-0.04};  // slight upward shift avoids floor bleed near feet
  double min_roi_px{8.0};

  int min_roi_points{2};
  double depth_cluster_gap_m{0.45};
  int min_cluster_points{2};
  double mad_scale_thresh{2.5};
  double min_mad_m{0.08};
  double prior_depth_gate_m{0.75};
  double sibling_mask_margin_px{4.0};
};

struct PriorTargetState {
  bool has_prior{false};
  double range_xy{0.0};
  double max_gate_m{0.75};
};

struct PixelBox {
  double x1{0.0};
  double y1{0.0};
  double x2{0.0};
  double y2{0.0};
};

struct ProjectedLidarPoint {
  double u{0.0};
  double v{0.0};
  double z_cam{0.0};
  Eigen::Vector3d p_base{Eigen::Vector3d::Zero()};
  double range_xy{0.0};
};

struct TargetFusionMatch {
  bool matched{false};
  Eigen::Vector3d position_base{Eigen::Vector3d::Zero()};
  double distance{0.0};
  double bearing{0.0};
  size_t roi_point_count{0};
  size_t cluster_point_count{0};
  size_t inlier_point_count{0};
  PixelBox inner_roi{};
  std::vector<Eigen::Vector3d> inlier_points_base;
};

struct DetectionCandidate {
  int target_id{0};
  std::string class_name;
  float confidence{0.0f};
  float reid_similarity{1.0f};
  std::array<float, 4> bbox{{0.0f, 0.0f, 0.0f, 0.0f}};
  float center_x{0.0f};
  float center_y{0.0f};
};

inline double computeMedian(std::vector<double> vals) {
  if (vals.empty()) return 0.0;
  const size_t n = vals.size();
  const size_t mid = n / 2;
  std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
  const double high = vals[mid];
  if ((n % 2) == 1) {
    return high;
  }
  const auto max_it = std::max_element(vals.begin(), vals.begin() + mid);
  return 0.5 * (*max_it + high);
}

/**
 * @brief Compute contracted inner bounding box ROI to prevent background/ground edge bleed.
 */
inline PixelBox computeInnerRoi(
    const std::array<float, 4>& bbox,
    int img_width,
    int img_height,
    const FusionConfig& cfg) {
  const double x1 = std::max(0.0, static_cast<double>(bbox[0]));
  const double y1 = std::max(0.0, static_cast<double>(bbox[1]));
  const double x2 = std::min(static_cast<double>(img_width), static_cast<double>(bbox[2]));
  const double y2 = std::min(static_cast<double>(img_height), static_cast<double>(bbox[3]));
  const double w = std::max(0.0, x2 - x1);
  const double h = std::max(0.0, y2 - y1);

  const double cx = 0.5 * (x1 + x2);
  const double cy = 0.5 * (y1 + y2) + cfg.roi_vertical_bias * h;

  const double rw = std::min(w, std::max(cfg.min_roi_px, w * std::clamp(cfg.roi_width_ratio, 0.1, 1.0)));
  const double rh = std::min(h, std::max(cfg.min_roi_px, h * std::clamp(cfg.roi_height_ratio, 0.1, 1.0)));

  PixelBox roi;
  roi.x1 = std::max(x1, cx - 0.5 * rw);
  roi.x2 = std::min(x2, cx + 0.5 * rw);
  roi.y1 = std::max(y1, cy - 0.5 * rh);
  roi.y2 = std::min(y2, cy + 0.5 * rh);
  return roi;
}

/**
 * @brief Project 3D LiDAR points into camera optical image plane and base_footprint coordinates.
 */
inline std::vector<ProjectedLidarPoint> projectLidarToCamera(
    const std::vector<Point3f>& points_lidar,
    const RigidTransform3D& T_cam_lidar,
    const RigidTransform3D& T_base_lidar,
    const CameraIntrinsics& K,
    const FusionConfig& cfg) {
  std::vector<ProjectedLidarPoint> projected;
  if (!K.isValid() || points_lidar.empty()) {
    return projected;
  }
  projected.reserve(points_lidar.size() / 2 + 16);

  for (const auto& pt : points_lidar) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    const Eigen::Vector3d p_lidar(pt.x, pt.y, pt.z);
    const Eigen::Vector3d p_cam = T_cam_lidar.transformPoint(p_lidar);
    if (p_cam.z() < cfg.min_cam_depth_m || p_cam.z() > cfg.max_cam_depth_m) {
      continue;
    }

    const double u = K.fx * (p_cam.x() / p_cam.z()) + K.cx;
    const double v = K.fy * (p_cam.y() / p_cam.z()) + K.cy;
    if (u < 0.0 || u >= static_cast<double>(K.width) ||
        v < 0.0 || v >= static_cast<double>(K.height)) {
      continue;
    }

    const Eigen::Vector3d p_base = T_base_lidar.transformPoint(p_lidar);
    if (p_base.z() < cfg.min_target_z_m || p_base.z() > cfg.max_target_z_m) {
      continue;
    }

    ProjectedLidarPoint out;
    out.u = u;
    out.v = v;
    out.z_cam = p_cam.z();
    out.p_base = p_base;
    out.range_xy = std::hypot(p_base.x(), p_base.y());
    projected.push_back(out);
  }
  return projected;
}

/**
 * @brief Associate projected LiDAR points falling inside a bbox inner ROI using
 *        sibling-bbox masking, Kalman-prior depth cluster selection, and MAD outlier rejection.
 */
inline TargetFusionMatch associateProjectedPointsToTarget(
    const std::vector<ProjectedLidarPoint>& projected_points,
    const std::array<float, 4>& bbox,
    const CameraIntrinsics& K,
    const FusionConfig& cfg,
    const std::vector<std::array<float, 4>>& sibling_bboxes = {},
    const PriorTargetState& prior = PriorTargetState{}) {
  TargetFusionMatch match;
  if (!K.isValid()) return match;
  if (bbox[2] <= bbox[0] || bbox[3] <= bbox[1]) return match;

  match.inner_roi = computeInnerRoi(bbox, K.width, K.height, cfg);
  if (match.inner_roi.x2 <= match.inner_roi.x1 ||
      match.inner_roi.y2 <= match.inner_roi.y1) {
    return match;
  }

  auto insideSibling = [&](double u, double v) {
    const double pad = std::max(0.0, cfg.sibling_mask_margin_px);
    for (const auto& sb : sibling_bboxes) {
      if (sb[2] <= sb[0] || sb[3] <= sb[1]) continue;
      if (u >= static_cast<double>(sb[0]) - pad &&
          u <= static_cast<double>(sb[2]) + pad &&
          v >= static_cast<double>(sb[1]) - pad &&
          v <= static_cast<double>(sb[3]) + pad) {
        return true;
      }
    }
    return false;
  };

  std::vector<ProjectedLidarPoint> clean_pts;
  std::vector<ProjectedLidarPoint> all_pts;
  for (const auto& pt : projected_points) {
    if (pt.u >= match.inner_roi.x1 && pt.u <= match.inner_roi.x2 &&
        pt.v >= match.inner_roi.y1 && pt.v <= match.inner_roi.y2) {
      all_pts.push_back(pt);
      if (!insideSibling(pt.u, pt.v)) {
        clean_pts.push_back(pt);
      }
    }
  }

  const int min_req = std::max(1, cfg.min_roi_points);
  std::vector<ProjectedLidarPoint> roi_pts =
      (static_cast<int>(clean_pts.size()) >= min_req) ? std::move(clean_pts) : std::move(all_pts);
  match.roi_point_count = roi_pts.size();

  if (static_cast<int>(roi_pts.size()) < min_req) {
    return match;
  }

  std::sort(roi_pts.begin(), roi_pts.end(),
            [](const ProjectedLidarPoint& a, const ProjectedLidarPoint& b) {
              return a.range_xy < b.range_xy;
            });

  // Partition sorted ranges into contiguous depth clusters.
  std::vector<std::pair<size_t, size_t>> clusters;
  size_t c_start = 0;
  for (size_t i = 1; i < roi_pts.size(); ++i) {
    if ((roi_pts[i].range_xy - roi_pts[i - 1].range_xy) > cfg.depth_cluster_gap_m) {
      clusters.emplace_back(c_start, i);
      c_start = i;
    }
  }
  clusters.emplace_back(c_start, roi_pts.size());

  const int min_cl_pts = std::max(1, cfg.min_cluster_points);
  auto clusterMedianRange = [&](const std::pair<size_t, size_t>& cl) {
    std::vector<double> rs;
    rs.reserve(cl.second - cl.first);
    for (size_t i = cl.first; i < cl.second; ++i) {
      rs.push_back(roi_pts[i].range_xy);
    }
    return computeMedian(std::move(rs));
  };

  std::pair<size_t, size_t> chosen = clusters.front();
  bool found_valid = false;
  if (prior.has_prior && std::isfinite(prior.range_xy) && prior.range_xy > 0.1) {
    // Select cluster consistent with Kalman-predicted depth to reject foreground crossing objects.
    double best_err = std::numeric_limits<double>::infinity();
    const double gate_m = (prior.max_gate_m > 0.1) ? prior.max_gate_m : cfg.prior_depth_gate_m;
    for (const auto& cl : clusters) {
      if (static_cast<int>(cl.second - cl.first) < min_cl_pts && cfg.min_roi_points > 1) {
        continue;
      }
      const double r_cl = clusterMedianRange(cl);
      const double err = std::abs(r_cl - prior.range_xy);
      if (err <= gate_m && err < best_err) {
        best_err = err;
        chosen = cl;
        found_valid = true;
      }
    }
    if (!found_valid) {
      // Only foreground/background mismatched cluster(s) visible -> let Kalman bridge or fallback.
      return match;
    }
  } else {
    // No established track yet: select nearest valid cluster (>= min_cluster_points) to avoid background walls.
    for (const auto& cl : clusters) {
      if (static_cast<int>(cl.second - cl.first) >= min_cl_pts) {
        chosen = cl;
        found_valid = true;
        break;
      }
    }
    if (!found_valid && cfg.min_roi_points > 1) {
      return match;
    }
  }

  const size_t cl_size = chosen.second - chosen.first;
  match.cluster_point_count = cl_size;

  std::vector<double> cluster_ranges;
  cluster_ranges.reserve(cl_size);
  for (size_t i = chosen.first; i < chosen.second; ++i) {
    cluster_ranges.push_back(roi_pts[i].range_xy);
  }
  const double r_med = computeMedian(cluster_ranges);

  std::vector<double> abs_devs;
  abs_devs.reserve(cl_size);
  for (double r : cluster_ranges) {
    abs_devs.push_back(std::abs(r - r_med));
  }
  const double mad = computeMedian(abs_devs);
  const double sigma = std::max(cfg.min_mad_m, 1.4826 * mad);
  const double limit = cfg.mad_scale_thresh * sigma;

  std::vector<double> xs, ys, zs;
  xs.reserve(cl_size);
  ys.reserve(cl_size);
  zs.reserve(cl_size);
  for (size_t i = chosen.first; i < chosen.second; ++i) {
    if (std::abs(roi_pts[i].range_xy - r_med) <= limit) {
      xs.push_back(roi_pts[i].p_base.x());
      ys.push_back(roi_pts[i].p_base.y());
      zs.push_back(roi_pts[i].p_base.z());
      match.inlier_points_base.push_back(roi_pts[i].p_base);
    }
  }

  if (xs.empty()) {
    return match;
  }

  match.inlier_point_count = xs.size();
  match.position_base = Eigen::Vector3d(
      computeMedian(xs),
      computeMedian(ys),
      computeMedian(zs));
  match.distance = std::hypot(match.position_base.x(), match.position_base.y());
  match.bearing = std::atan2(match.position_base.y(), match.position_base.x());
  match.matched = std::isfinite(match.distance) && match.distance > 1e-3;
  return match;
}

/**
 * @brief Compute horizontal bearing (+left/CCW in base_footprint) from a pixel coordinate.
 */
inline double computeVisualBearing(
    double pixel_x,
    double pixel_y,
    const CameraIntrinsics& K,
    const RigidTransform3D& T_base_cam,
    bool has_base_cam_tf) {
  if (!K.isValid()) return 0.0;
  const double x_norm = (pixel_x - K.cx) / K.fx;
  const double y_norm = (pixel_y - K.cy) / K.fy;
  if (has_base_cam_tf) {
    const Eigen::Vector3d ray_cam(x_norm, y_norm, 1.0);
    const Eigen::Vector3d ray_base = T_base_cam.transformDirection(ray_cam);
    return std::atan2(ray_base.y(), ray_base.x());
  }
  // Standard REP-103 camera_optical_frame fallback: +X right, +Z forward -> +left is -x_norm
  return std::atan2(-x_norm, 1.0);
}

/**
 * @brief Select primary detection matching BehaviorState lock or highest-scoring unlocked candidate.
 */
inline int selectPrimaryCandidateIndex(
    const std::vector<DetectionCandidate>& candidates,
    int locked_target_id,
    const std::string& preferred_class) {
  if (candidates.empty()) return -1;

  if (locked_target_id > 0) {
    for (size_t i = 0; i < candidates.size(); ++i) {
      if (candidates[i].target_id == locked_target_id) {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  int best_idx = -1;
  double best_score = -1.0;
  for (size_t i = 0; i < candidates.size(); ++i) {
    const auto& c = candidates[i];
    const double area = std::max(0.0, static_cast<double>(c.bbox[2] - c.bbox[0])) *
                        std::max(0.0, static_cast<double>(c.bbox[3] - c.bbox[1]));
    const double class_bonus =
        (!preferred_class.empty() && c.class_name == preferred_class) ? 2.0 : 1.0;
    const double reid = std::max(0.25, static_cast<double>(c.reid_similarity));
    const double score = class_bonus * static_cast<double>(c.confidence) * reid + 1e-6 * area;
    if (score > best_score) {
      best_score = score;
      best_idx = static_cast<int>(i);
    }
  }
  return best_idx;
}

}  // namespace go2_fusion
