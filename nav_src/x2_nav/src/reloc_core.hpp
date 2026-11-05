// Shared relocalisation core for localizer_offline (bag) and localizer_live (ROS node).
// Both executables call exactly this code, so a live run can be checked against an
// offline replay of the same data bit-for-bit (when no message is lost).
//
// Conventions:
//   T_odom   camera_init <- body      (Point-LIO /aft_mapped_to_init; body = IMU)
//   offset   map <- camera_init       (what this code estimates; 4-DOF, gravity-aligned)
//   map pose map <- body = offset * T_odom
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>
#include <yaml-cpp/yaml.h>

#include "icp_localizer.h"

namespace x2reloc {

using M4D = Eigen::Matrix4d;

inline M4D inv(const M4D &T) {
  M4D I = M4D::Identity();
  I.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
  I.block<3, 1>(0, 3) = -T.block<3, 3>(0, 0).transpose() * T.block<3, 1>(0, 3);
  return I;
}
inline M4D yawT(double x, double y, double z, double yaw_rad) {
  M4D T = M4D::Identity();
  T.block<3, 3>(0, 0) = Eigen::AngleAxisd(yaw_rad, V3D::UnitZ()).toRotationMatrix();
  T.block<3, 1>(0, 3) = V3D(x, y, z);
  return T;
}
inline double ang_deg(const M3D &R) { return Eigen::AngleAxisd(R).angle() * 180.0 / M_PI; }
inline double yaw_deg(const M4D &T) { return std::atan2(T(1, 0), T(0, 0)) * 180.0 / M_PI; }
inline CloudType::Ptr voxel(const CloudType::Ptr &in, double leaf) {
  CloudType::Ptr out(new CloudType);
  pcl::VoxelGrid<PointType> vg;
  vg.setLeafSize(leaf, leaf, leaf);
  vg.setInputCloud(in);
  vg.filter(*out);
  return out;
}

// Drift guard (see Tracker). A config without guard_enable = guard off, so old configs keep
// their exact behaviour (bit-identical). Defaults = the values in config/localizer_x2.yaml.
struct GuardParams {
  bool enable = false;
  int window = 5;               // ICP attempts: references = corrections accepted in the last `window` attempts
  int yaw_smooth = 10;          // frames: odometry yaw is averaged over this many frames (gait sway) for `rot`
  double trans_m = 0.45;        // a  [m]
  double trans_per_m = 0.05;    // b  [m per m of odometry path]
  double yaw_deg = 4.5;         // c  [deg]
  double yaw_per_m_deg = 0.5;   // d  [deg per m of odometry path]
  double yaw_per_deg = 0.05;    // e  [deg per deg of odometry rotation (range of the smoothed yaw)]
};

struct Params {
  ICPConfig icp;
  int every = 10, accum = 1;
  double search_path_m = 3.0, search_xy_step = 1.0, search_yaw_step_deg = 30.0, search_inlier_dist = 0.2;
  GuardParams guard;
  static Params load(const std::string &path) {
    YAML::Node y = YAML::LoadFile(path);
    Params p;
    p.icp.rough_scan_resolution = y["rough_scan_resolution"].as<double>();
    p.icp.rough_map_resolution = y["rough_map_resolution"].as<double>();
    p.icp.rough_max_iteration = y["rough_max_iteration"].as<int>();
    p.icp.rough_score_thresh = y["rough_score_thresh"].as<double>();
    p.icp.refine_scan_resolution = y["refine_scan_resolution"].as<double>();
    p.icp.refine_map_resolution = y["refine_map_resolution"].as<double>();
    p.icp.refine_max_iteration = y["refine_max_iteration"].as<int>();
    p.icp.refine_score_thresh = y["refine_score_thresh"].as<double>();
    p.icp.yaw_only = y["yaw_only"].as<bool>();
    p.icp.lock_z = y["lock_z"].as<bool>();
    p.every = y["every_n_frames"].as<int>();
    p.accum = y["accum_scans"].as<int>();
    p.search_path_m = y["search_path_m"].as<double>();
    p.search_xy_step = y["search_xy_step"].as<double>();
    p.search_yaw_step_deg = y["search_yaw_step_deg"].as<double>();
    p.search_inlier_dist = y["search_inlier_dist"].as<double>();
    GuardParams &g = p.guard;
    if (y["guard_enable"]) g.enable = y["guard_enable"].as<bool>();
    if (y["guard_window"]) g.window = y["guard_window"].as<int>();
    if (y["guard_yaw_smooth"]) g.yaw_smooth = y["guard_yaw_smooth"].as<int>();
    if (y["guard_trans_m"]) g.trans_m = y["guard_trans_m"].as<double>();
    if (y["guard_trans_per_m"]) g.trans_per_m = y["guard_trans_per_m"].as<double>();
    if (y["guard_yaw_deg"]) g.yaw_deg = y["guard_yaw_deg"].as<double>();
    if (y["guard_yaw_per_m_deg"]) g.yaw_per_m_deg = y["guard_yaw_per_m_deg"].as<double>();
    if (y["guard_yaw_per_deg"]) g.yaw_per_deg = y["guard_yaw_per_deg"].as<double>();
    if (g.window < 1 || g.yaw_smooth < 1) throw std::runtime_error("guard_window and guard_yaw_smooth must be >= 1");
    return p;
  }
};

struct Seed { double x, y, yaw_deg; };
struct Cand { M4D T; double inl, rms; };

// seeds over the map's xy bounding box (no prior at all)
inline std::vector<Seed> global_seeds(const CloudType::Ptr &map_coarse, double xy_step, double yaw_step) {
  PointType mn, mx;
  pcl::getMinMax3D(*map_coarse, mn, mx);
  std::vector<Seed> s;
  for (double x = mn.x; x <= mx.x; x += xy_step)
    for (double y = mn.y; y <= mx.y; y += xy_step)
      for (double yaw = 0; yaw < 360.0 - 1e-6; yaw += yaw_step) s.push_back({x, y, yaw});
  return s;
}
// seeds in a window around a rough prior (operator placed the robot "about here")
inline std::vector<Seed> local_seeds(double cx, double cy, double cyaw, double radius, double xy_step,
                                     double yaw_range, double yaw_step) {
  std::vector<Seed> s;
  for (double dx = -radius; dx <= radius + 1e-9; dx += xy_step)
    for (double dy = -radius; dy <= radius + 1e-9; dy += xy_step)
      for (double dyaw = -yaw_range; dyaw <= yaw_range + 1e-9; dyaw += yaw_step)
        s.push_back({cx + dx, cy + dy, cyaw + dyaw});
  return s;
}

// Register `sub` (a submap in camera_init) against the map from every seed (z = 0).
// Coarse ICP at 0.5 m, rank by inlier ratio, refine the 20 best distinct coarse results
// with two shrinking gates, de-duplicate the REFINED results, best first.
inline std::vector<Cand> search(const CloudType::Ptr &map, const CloudType::Ptr &sub,
                                const std::vector<Seed> &seeds, const Params &P) {
  CloudType::Ptr sub_c = voxel(sub, 0.5), sub_f = voxel(sub, 0.25);
  CloudType::Ptr map_c = voxel(map, 0.5), map_f = voxel(map, 0.25);
  pcl::IterativeClosestPoint<PointType, PointType> coarse, fine;
  if (P.icp.yaw_only) {
    auto est = std::make_shared<TransformationEstimationYawXYZ<PointType>>(P.icp.lock_z);
    coarse.setTransformationEstimation(est);
    fine.setTransformationEstimation(est);
  }
  coarse.setInputTarget(map_c);
  coarse.setMaxCorrespondenceDistance(1.5);
  coarse.setMaximumIterations(20);
  coarse.setInputSource(sub_c);
  fine.setInputTarget(map_f);
  fine.setMaximumIterations(30);
  fine.setInputSource(sub_f);
  pcl::KdTreeFLANN<PointType> kd;
  kd.setInputCloud(map_f);
  const double s_inl = P.search_inlier_dist;
  auto score = [&](const M4D &T, double &rms) {
    CloudType tmp;
    pcl::transformPointCloud(*sub_f, tmp, T.cast<float>());
    std::vector<int> id(1);
    std::vector<float> d2(1);
    size_t inl = 0;
    double se = 0;
    for (auto &p : tmp.points)
      if (kd.nearestKSearch(p, 1, id, d2) > 0 && d2[0] < s_inl * s_inl) { ++inl; se += d2[0]; }
    rms = inl ? std::sqrt(se / inl) : -1.0;
    return double(inl) / tmp.size();
  };
  std::vector<Cand> cands;
  CloudType dummy;
  for (const Seed &sd : seeds) {
    coarse.align(dummy, yawT(sd.x, sd.y, 0.0, sd.yaw_deg * M_PI / 180.0).cast<float>());
    if (!coarse.hasConverged()) continue;
    double rms;
    M4D T = coarse.getFinalTransformation().cast<double>();
    cands.push_back({T, score(T, rms), rms});
  }
  std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.inl > b.inl; });
  auto same = [](const M4D &a, const M4D &b) {
    return (a.block<3, 1>(0, 3) - b.block<3, 1>(0, 3)).norm() < 0.3 &&
           ang_deg(a.block<3, 3>(0, 0).transpose() * b.block<3, 3>(0, 0)) < 5.0;
  };
  std::vector<Cand> coarse_top, refined, top;
  for (auto &c : cands) {
    bool dup = false;
    for (auto &t : coarse_top) if (same(t.T, c.T)) { dup = true; break; }
    if (dup) continue;
    coarse_top.push_back(c);
    if (coarse_top.size() >= 20) break;
  }
  for (auto &c : coarse_top) {
    M4D T = c.T;
    for (double gate : {0.5, 0.2}) {
      fine.setMaxCorrespondenceDistance(gate);
      fine.align(dummy, T.cast<float>());
      T = fine.getFinalTransformation().cast<double>();
    }
    double rms;
    double inl = score(T, rms);
    refined.push_back({T, inl, rms});
  }
  std::sort(refined.begin(), refined.end(), [](const Cand &a, const Cand &b) { return a.inl > b.inl; });
  for (auto &c : refined) {
    bool dup = false;
    for (auto &t : top) if (same(t.T, c.T)) { dup = true; break; }
    if (!dup) top.push_back(c);
  }
  return top;
}

// Tracking, mirroring localizer_node::timerCB at every `every` frames.
//
// DRIFT GUARD (P.guard.enable). ICP can be confidently wrong: on C6 an unmapped banner on a glass
// wall dragged the pose 0.6 m / 17 deg in small ACCEPTED steps with fitness getting better. The
// guard checks every successful ICP proposal against the corrections accepted in the last
// `window` attempts (the "references"; at startup the search result is the only one). For EACH
// reference i, with the robot's CURRENT odometry pose T_odom:
//   dev_m   = |(P * T_odom).t - (O_i * T_odom).t|      (like jump_m)
//   dev_deg = |yaw(P) - yaw(O_i)|                      (like jump_deg; 4-DOF offsets)
//   dev_m   <= trans_m + trans_per_m * path_i
//   dev_deg <= yaw_deg + yaw_per_m_deg * path_i + yaw_per_deg * rot_i
// path_i = odometry path length since reference i; rot_i = range (max - min) of the odometry's
// world-frame yaw since reference i, averaged over `yaw_smooth` frames (gait sway). Checking ALL
// recent references, not only the last one, is what catches SLOW drift: each small step passes
// against the previous correction but not against those a few seconds older. If any check fails
// the attempt is REJECTED (offset kept, a.guard = true). Rejected proposals never become
// references. If every reference is older than the window (a long run of rejections), the newest
// accepted one stays the reference, so a robot that stands still keeps being rejected (the
// follower stops after 8 rejections in a row); while it moves, the budget grows with path/rot.
// There is no automatic re-anchoring: a localizer stuck in guard rejections needs a restart
// (re-localisation) or enough motion for the budget to admit the proposal. ICP failures (rough /
// refine thresholds) add no reference but count as attempts for the window. Parameters and the
// evidence for them: config/localizer_x2.yaml.
class Tracker {
public:
  struct Attempt {
    bool tried = false, ok = false; double rough = -1, refine = -1, jump_m = 0, jump_deg = 0;
    // guard (filled when the guard ran, i.e. ICP succeeded and guard enabled): worst reference
    bool guard_ran = false, guard = false; double g_dev_m = 0, g_bud_m = 0, g_dev_deg = 0, g_bud_deg = 0;
  };

  Tracker(const Params &P, const std::string &map_path, const M4D &init) : P_(P), loc_(P.icp), offset_(init) {
    ok_map_ = loc_.loadMap(map_path);
  }
  bool mapLoaded() const { return ok_map_; }
  const M4D &offset() const { return offset_; }

  // feed one frame (odometry pose + deskewed world-frame scan); returns the attempt record
  Attempt step(const M4D &T_odom, const CloudType::Ptr &world) {
    recent_.push_back({T_odom, world});
    while (int(recent_.size()) > P_.accum) recent_.pop_front();
    if (P_.guard.enable) guard_odom(T_odom);
    Attempt a;
    if (n_++ % size_t(P_.every) != 0) return a;
    a.tried = true;
    CloudType::Ptr input(new CloudType);
    M4D T_bo = inv(T_odom);
    for (auto &r : recent_) {
      CloudType tmp;
      pcl::transformPointCloud(*r.second, tmp, T_bo.cast<float>());
      *input += tmp;
    }
    loc_.setInput(input);
    M4F guess = (offset_ * T_odom).cast<float>();
    a.ok = loc_.align(guess);
    a.rough = loc_.lastRoughScore();
    a.refine = loc_.lastRefineScore();
    if (a.ok) {
      M4D noff = guess.cast<double>() * inv(T_odom);
      if (P_.guard.enable && !guard_check(noff, T_odom, a)) {
        a.ok = false;   // REJECTED by the guard: keep the old offset; jump_m/jump_deg stay 0
        a.guard = true;
      } else {
        // jump = how far the ROBOT's map pose moves (old vs new correction on the same odom
        // pose); comparing correction translations would mix in yaw * distance-from-origin
        a.jump_m = ((noff * T_odom).block<3, 1>(0, 3) - (offset_ * T_odom).block<3, 1>(0, 3)).norm();
        a.jump_deg = ang_deg(offset_.block<3, 3>(0, 0).transpose() * noff.block<3, 3>(0, 0));
        offset_ = noff;
        if (P_.guard.enable) guard_accept(noff);
      }
    }
    if (P_.guard.enable) ++att_;
    return a;
  }

private:
  struct Ref { M4D off; size_t att; double path, ymin, ymax; };

  // per frame: odometry path length and net world-frame yaw (deg), yaw smoothed over yaw_smooth frames
  void guard_odom(const M4D &T_odom) {
    if (have_prev_) {
      path_ += (T_odom.block<3, 1>(0, 3) - prev_.block<3, 1>(0, 3)).norm();
      const M3D dR = T_odom.block<3, 3>(0, 0) * prev_.block<3, 3>(0, 0).transpose();
      yaw_ += std::atan2(dR(1, 0), dR(0, 0)) * 180.0 / M_PI;
    }
    prev_ = T_odom;
    have_prev_ = true;
    ybuf_.push_back(yaw_);
    ysum_ += yaw_;
    if (int(ybuf_.size()) > P_.guard.yaw_smooth) { ysum_ -= ybuf_.front(); ybuf_.pop_front(); }
    ys_ = ysum_ / ybuf_.size();
    if (refs_.empty()) refs_.push_back({offset_, 0, path_, ys_, ys_});   // startup: the search result
    for (auto &r : refs_) { r.ymin = std::min(r.ymin, ys_); r.ymax = std::max(r.ymax, ys_); }
  }
  // true = proposal consistent with every reference in the window; fills the worst one into `a`
  bool guard_check(const M4D &P, const M4D &T_odom, Attempt &a) const {
    const GuardParams &g = P_.guard;
    // live references (oldest first): accepted within the last `window` attempts; none -> the newest
    size_t k0 = 0;
    while (k0 < refs_.size() && att_ - refs_[k0].att > size_t(g.window)) ++k0;
    if (k0 == refs_.size()) k0 = refs_.size() - 1;
    const V3D pP = (P * T_odom).block<3, 1>(0, 3);
    bool ok = true;
    double worst = -1;
    for (size_t k = k0; k < refs_.size(); ++k) {
      const Ref &r = refs_[k];
      const double dm = (pP - (r.off * T_odom).block<3, 1>(0, 3)).norm();
      const double dd = ang_deg(r.off.block<3, 3>(0, 0).transpose() * P.block<3, 3>(0, 0));
      const double path = path_ - r.path;
      const double bm = g.trans_m + g.trans_per_m * path;
      const double bd = g.yaw_deg + g.yaw_per_m_deg * path + g.yaw_per_deg * (r.ymax - r.ymin);
      const double sc = std::max(dm / bm, dd / bd);
      if (sc > worst) { worst = sc; a.g_dev_m = dm; a.g_bud_m = bm; a.g_dev_deg = dd; a.g_bud_deg = bd; }
      if (dm > bm || dd > bd) ok = false;
    }
    a.guard_ran = true;
    return ok;
  }
  void guard_accept(const M4D &noff) {
    refs_.push_back({noff, att_, path_, ys_, ys_});
    while (refs_.size() > 1 && att_ - refs_.front().att > size_t(P_.guard.window)) refs_.pop_front();
  }

  Params P_;
  ICPLocalizer loc_;
  M4D offset_;
  bool ok_map_ = false;
  size_t n_ = 0;
  std::deque<std::pair<M4D, CloudType::Ptr>> recent_;
  // guard state (untouched when the guard is disabled)
  size_t att_ = 0;                 // ICP attempts so far
  bool have_prev_ = false;
  M4D prev_ = M4D::Identity();
  double path_ = 0, yaw_ = 0, ysum_ = 0, ys_ = 0;
  std::deque<double> ybuf_;
  std::deque<Ref> refs_;
};

}  // namespace x2reloc
