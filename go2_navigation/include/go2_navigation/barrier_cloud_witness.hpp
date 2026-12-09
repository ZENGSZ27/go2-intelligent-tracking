#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include <limits>
#include <utility>
#include <cstddef>

namespace go2_navigation {

struct BarrierPoint3 { double x{},y{},z{}; };
// All poses and finite hits in the SAME ground-referenced odom frame at stamp_ns.
struct BarrierCloudFrame {
  std::int64_t stamp_ns{};
  BarrierPoint3 sensor{};
  double robot_x{},robot_y{},robot_yaw{};
  std::vector<BarrierPoint3> points;
  std::int64_t now_ns{}; // Same clock as stamp_ns; never wall/steady vs ROS time.
};
struct BarrierPlaneSeed { double x{},y{},heading{}; };

// Diagnostic only: cumulative open-path reasons and latest examined geometry.
struct BarrierWitnessStats {
  std::uint64_t open_calls{},bad_frame{},bad_stamp{},pose_changed{},near_veto{},no_match{},gaps{},clear_frames{},missing{};
  unsigned clear_run{};
  std::size_t anchors{},far_hits{};
  double unmatched_y=std::numeric_limits<double>::quiet_NaN(),unmatched_z=unmatched_y;
};
// Verifies disappearance of a measured transverse surface only. NOT a free
// space detector or independent motion permission. No ray without a finite
// physical return and no ray passing over the enrolled low band is evidence.
class BarrierCloudWitness {
 public:
  const BarrierWitnessStats& stats() const { return stats_; }
  bool armed() const { return armed_; }
  void reset() { *this=BarrierCloudWitness{}; }

  // Caller already confirmed a route-spanning cross section with independent
  // sealed-scan geometry. Repeated stationary cloud observations are required;
  // an unarmed result does not authorize the caller to release its hold.
  bool observeClosed(const BarrierCloudFrame& f,const BarrierPlaneSeed& seed) {
    if (armed_) return true;
    if (!admit(f) || !std::isfinite(seed.x) || !std::isfinite(seed.y) ||
        !std::isfinite(seed.heading)) { enrollment_=0; return false; }
    if (enrollment_ && (gap_>max_gap || !samePose(f) ||
        std::hypot(seed.x-initial_.x,seed.y-initial_.y)>.10 ||
        std::abs(delta(seed.heading,initial_.heading))>.10)) enrollment_=0;
    if (!enrollment_) {
      if (!fit(f,seed)) return false;
      Evidence e=gather(f);
      if (e.block_before || !spansBothBands(e.surface)) return false;
      anchors_=e.surface; stats_.anchors=anchors_.size(); initial_=seed; rx_=f.robot_x; ry_=f.robot_y; yaw_=f.robot_yaw;
      enrollment_=1; since_=f.stamp_ns; return false;
    }
    const Evidence e=gather(f);
    if (e.block_before || !allMatched(e.surface)) { enrollment_=0;return false; }
    ++enrollment_;
    armed_=enrollment_>=3 && f.stamp_ns-since_>=120000000LL;
    return armed_;
  }

  // A true result means a positive later observation independently traversed
  // every enrolled surface sample on multiple fresh scans, with no near hit.
  // Caller keeps all planner safety and identity constraints and clears its
  // latch explicitly. On missing TF, call noteMissing() and retain hold.
  bool observeOpen(const BarrierCloudFrame& f) {
    ++stats_.open_calls;
    stats_.far_hits=0; stats_.unmatched_y=stats_.unmatched_z=std::numeric_limits<double>::quiet_NaN();
    if (!armed_) return false;
    if (!admit(f)) {
      if (!stampOK(f)) ++stats_.bad_stamp; else ++stats_.bad_frame;
      clear_run_=stats_.clear_run=0; return false;
    }
    if (!samePose(f)) { ++stats_.pose_changed; clear_run_=stats_.clear_run=0; return false; }
    if (gap_>max_gap) { ++stats_.gaps; clear_run_=0; }
    const Evidence e=gather(f,true);
    stats_.far_hits=e.far.size();
    if (e.veto) { ++stats_.near_veto; clear_run_=stats_.clear_run=0; return false; }
    P unmatched{stats_.unmatched_y,stats_.unmatched_z};
    if (!allMatched(e.far,&unmatched)) {
      ++stats_.no_match; stats_.unmatched_y=unmatched.y;stats_.unmatched_z=unmatched.z;
      clear_run_=stats_.clear_run=0;return false;
    }
    if (!clear_run_) since_=f.stamp_ns;
    ++clear_run_;++stats_.clear_frames;stats_.clear_run=clear_run_;
    return clear_run_>=3 && f.stamp_ns-since_>=120000000LL;
  }
  void noteMissing() { ++stats_.missing; clear_run_=stats_.clear_run=0; if (!armed_) enrollment_=0; }

 private:
  struct P { double y,z; };
  struct Evidence { std::vector<P> surface,far; bool block_before{},veto{}; };
  static constexpr std::int64_t max_gap=450000000LL;
  static bool finite(BarrierPoint3 p) { return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z); }
  static double delta(double a,double b) { return std::remainder(a-b,6.283185307179586); }
  bool stampOK(const BarrierCloudFrame& f) const {
    return f.stamp_ns>0 && f.now_ns>=f.stamp_ns && f.now_ns-f.stamp_ns<=250000000LL && f.stamp_ns>last_;
  }
  bool admit(const BarrierCloudFrame& f) {
    if (!stampOK(f) || !finite(f.sensor) || !std::isfinite(f.robot_x) ||
        !std::isfinite(f.robot_y) || !std::isfinite(f.robot_yaw) || f.points.empty() ||
        f.points.size()>100000) return false;
    gap_=f.stamp_ns-last_; last_=f.stamp_ns;return true;
  }
  bool samePose(const BarrierCloudFrame& f) const {
    return std::hypot(f.robot_x-rx_,f.robot_y-ry_)<=.01 &&
           std::abs(delta(f.robot_yaw,yaw_))<=.00872664626; // 0.5 degrees
  }
  bool fit(const BarrierCloudFrame& f,const BarrierPlaneSeed& seed) {
    // In seed coordinates regress longitudinal position against lateral
    // position using nearby low positive returns; never use world +X or a
    // known fixture pose. Seed only seeds a locally observed surface fit.
    const double c=std::cos(seed.heading),s=std::sin(seed.heading);
    double u=0.,v=0.,uu=0.,uv=0.; std::vector<P> p;
    for (auto q:f.points) {
      if (!usablePoint(f,q) || q.z<.035 || q.z>.265) continue;
      const double dx=q.x-seed.x,dy=q.y-seed.y,l=-s*dx+c*dy,a=c*dx+s*dy;
      if (std::abs(l)>.45 || std::abs(a)>.14) continue;
      u+=l;v+=a;uu+=l*l;uv+=l*a;p.push_back({l,a});
    }
    if (p.size()<18) return false;
    const double n=static_cast<double>(p.size()); u/=n;v/=n;
    const double variance=uu/n-u*u;
    if (variance<.025) return false;
    const double slope=(uv/n-u*v)/variance, offset=v-slope*u;
    if (std::abs(slope)>.18 || std::abs(offset)>.12) return false;
    double square=0.;
    for (const auto& k:p) {
      const double er=k.z-offset-slope*k.y; square+=er*er;
      if (std::abs(er)>.065) return false;
    }
    if (std::sqrt(square/n)>.025) return false;
    const double h=seed.heading-std::atan(slope); nx_=std::cos(h);ny_=std::sin(h);
    cx_=seed.x+offset*c;cy_=seed.y+offset*s;
    const double ds=nx_*(cx_-f.sensor.x)+ny_*(cy_-f.sensor.y);
    return ds>.30 && ds<2.30;
  }
  static bool usablePoint(const BarrierCloudFrame& f,BarrierPoint3 p) {
    if (!finite(p)) return false;
    const double dx=p.x-f.sensor.x,dy=p.y-f.sensor.y,dz=p.z-f.sensor.z;
    // Unitree L1 simulator's configured [0.15, 15] m. Clipped rays do
    // not constitute positive evidence even when encoded as finite points.
    const double rr=dx*dx+dy*dy+dz*dz;
    return rr>.15*.15 && rr<14.98*14.98;
  }
  struct Floor { bool valid{}; double a{},b{},c{}; std::vector<P> hull; };
  // P.y/P.z here parameterize longitudinal/lateral floor coordinates.
  static double cross(P a,P b,P c) {
    return (b.y-a.y)*(c.z-a.z)-(b.z-a.z)*(c.y-a.y);
  }
  static std::vector<P> convexHull(std::vector<P> p) {
    std::sort(p.begin(),p.end(),[](P a,P b){return a.y<b.y || (a.y==b.y && a.z<b.z);});
    p.erase(std::unique(p.begin(),p.end(),[](P a,P b){return a.y==b.y&&a.z==b.z;}),p.end());
    if(p.size()<3)return {};
    std::vector<P> h;
    for(P v:p){while(h.size()>=2 && cross(h[h.size()-2],h.back(),v)<=0) h.pop_back();h.push_back(v);}
    const auto lower=h.size();
    for(std::size_t i=p.size()-1;i-->0;){P v=p[i];while(h.size()>lower && cross(h[h.size()-2],h.back(),v)<=0)h.pop_back();h.push_back(v);}
    h.pop_back();return h;
  }
  static bool interpolated(const std::vector<P>& hull,P q){
    if(hull.size()<3)return false;
    for(std::size_t i=0;i<hull.size();++i){
      const P a=hull[i],b=hull[(i+1)%hull.size()];
      if(cross(a,b,q)<.010*std::hypot(b.y-a.y,b.z-a.z))return false;
    }
    return true;
  }
  // Independent flanks only. Coordinates in the measured plane basis, heights
  // in the ground-referenced odom frame. Never fit the candidate ray itself.
  Floor floorFit(const BarrierCloudFrame& f) const {
    struct Sample {double x,y,z;}; std::vector<Sample> samples;
    unsigned count[2][2]{};
    for (auto p:f.points) {
      if (!usablePoint(f,p) || std::abs(p.z)>.015) continue;
      const double dx=p.x-cx_,dy=p.y-cy_,x=nx_*dx+ny_*dy,y=-ny_*dx+nx_*dy;
      if (x<-.30 || x>1.25 || std::abs(y)<.50 || std::abs(y)>1.25) continue;
      // A flank endpoint may have arrived through the tested central patch:
      // in that case it is NOT independent corroboration.
      const double sx=nx_*(f.sensor.x-cx_)+ny_*(f.sensor.y-cy_);
      const double sy=-ny_*(f.sensor.x-cx_)+nx_*(f.sensor.y-cy_);
      if (x>0 && sx<0) {
        const double t=-sx/(x-sx);
        const double iy=sy+t*(y-sy),iz=f.sensor.z+t*(p.z-f.sensor.z);
        if (std::abs(iy)<=.45 && iz>=.035 && iz<=.265) continue;
      }
      ++count[y>0][x>.25]; samples.push_back({x,y,p.z});
    }
    // Both flanks independently span depth; reject weak or singular support.
    for(unsigned i=0;i<2;++i)
      if(count[i][0]+count[i][1]<6 || count[0][i]+count[1][i]<6)return {};
    if (samples.size()<24) return {};
    double mx=0,my=0,mz=0;
    for(auto p:samples){mx+=p.x;my+=p.y;mz+=p.z;}
    const double n=static_cast<double>(samples.size());mx/=n;my/=n;mz/=n;
    double xx=0,yy=0,xy=0,xz=0,yz=0;
    for(auto p:samples){const double x=p.x-mx,y=p.y-my,z=p.z-mz;
      xx+=x*x;yy+=y*y;xy+=x*y;xz+=x*z;yz+=y*z;}
    const double det=xx*yy-xy*xy;
    if(xx/n<.02 || yy/n<.20 || det/(n*n)<.005) return {};
    const double a=(xz*yy-yz*xy)/det,b=(yz*xx-xz*xy)/det,c=mz-a*mx-b*my;
    if (!std::isfinite(a+b+c) || std::hypot(a,b)>.01 || std::abs(c)>.008) return {};
    double sq=0;for(auto p:samples){const double err=p.z-(a*p.x+b*p.y+c);
      if (std::abs(err)>.012) return {};
      sq += err*err;
    }
    if (sq/n>.005*.005) return {};
    std::vector<P> xy_points;xy_points.reserve(samples.size());
    for(auto q:samples)xy_points.push_back({q.x,q.y});
    auto hull=convexHull(std::move(xy_points));
    if(hull.size()<3)return {};
    return {true,a,b,c,std::move(hull)};
  }
  Evidence gather(const BarrierCloudFrame& f,bool qualify_floor=false) const {
    Evidence out; const double ds=nx_*(cx_-f.sensor.x)+ny_*(cy_-f.sensor.y);
    if (!(ds>.30 && ds<2.30)) {out.veto=true;out.block_before=true;return out;}
    Floor floor{};bool checked_floor=false;
    for (auto p:f.points) {
      if (!usablePoint(f,p)) continue;
      const double dx=p.x-f.sensor.x,dy=p.y-f.sensor.y,dz=p.z-f.sensor.z;
      const double proj=dx*nx_+dy*ny_; if (proj<=.01) continue;
      const double a=ds/proj, x=f.sensor.x+a*dx-cx_, y=f.sensor.y+a*dy-cy_;
      const P ix{-ny_*x+nx_*y,f.sensor.z+a*dz};
      if (std::abs(ix.y)>.45 || ix.z<.035 || ix.z>.265) continue;
      const double beyond=proj-ds;
      bool floor_witness=false;
      if (qualify_floor && beyond>=.20 && beyond<.35 && std::abs(p.z)<=.015) {
        if (!checked_floor) { floor=floorFit(f);checked_floor=true; }
        const double lateral=-ny_*(p.x-cx_)+nx_*(p.y-cy_);
        // Finite ray crossed an enrolled low cell before hitting this floor.
        // Restrict interpolation to the independently supported central strip.
        floor_witness=floor.valid && std::abs(lateral)<=.65 && interpolated(floor.hull,{beyond,lateral}) &&
          std::abs(p.z-(floor.a*beyond+floor.b*lateral+floor.c))<=.015;
      }
      if (beyond<.35 && !floor_witness) out.veto=true;
      if (beyond<-.06) out.block_before=true;
      if (std::abs(beyond)<=.06) out.surface.push_back(ix);
      if (beyond>=.35 || floor_witness) out.far.push_back(ix);
    }
    return out;
  }
  static bool spansBothBands(const std::vector<P>& p) {
    if (p.size()<18 || p.size()>1024) return false;
    bool bins[2][9]{};
    for (const auto& a:p) {
      const int i=std::max(0,std::min(8,static_cast<int>((a.y+.45)/.10)));
      if (a.z>=.065 && a.z<.15) bins[0][i]=true;
      if (a.z>=.15 && a.z<=.25) bins[1][i]=true;
    }
    for (const auto& row:bins) for (bool occupied:row) if (!occupied) return false;
    return true;
  }
  bool allMatched(const std::vector<P>& hits,P* missing=nullptr) const {
    if (anchors_.empty()) return false;
    for (const auto& a:anchors_) {
      bool found=false; for (const auto& p:hits) {
        const double y=a.y-p.y,z=a.z-p.z;
        if (y*y+z*z<=.04*.04) {found=true;break;}
      }
      if (!found) { if (missing) *missing=a; return false; }
    }
    return true;
  }
  BarrierWitnessStats stats_{};
  bool armed_{}; unsigned enrollment_{},clear_run_{};
  std::int64_t last_{},gap_{},since_{};
  double nx_{},ny_{},cx_{},cy_{},rx_{},ry_{},yaw_{};
  BarrierPlaneSeed initial_{}; std::vector<P> anchors_;
};
} // namespace go2_navigation
