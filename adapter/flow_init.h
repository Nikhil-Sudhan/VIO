// SPDX-License-Identifier: GPL-3.0-or-later
// Measured starting state for a moving rig with a downward camera and range finder.
//
//  * AttitudeTracker: orientation relative to gravity. Seeded from an IMU-measured
//    rest (fast_init.h) or from a running filter, then carried forward by
//    integrating the bias-corrected gyro. No vision involved.
//  * flow_range_velocity(): velocity from image tracks between two frames, scaled
//    by the measured range to the floor. Every tracked point is intersected with
//    the floor plane at both times; a static floor point gives the rig's
//    displacement directly. The median over all tracks is used and the spread is
//    reported, so a scene that is not one flat floor is detected, not hidden.
//
// Together they give attitude + velocity + gyro bias in one frame interval, which
// removes the "hold still until the filter starts" wait. Nothing here is assumed:
// if the tracks, the range or the agreement between tracks is missing, no state
// is produced. Pure Eigen, testable without OpenVINS.
#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>
#include <Eigen/Dense>

inline Eigen::Matrix3d so3_exp(const Eigen::Vector3d &w) {
  const double a=w.norm();
  if(a<1e-12) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(a,w/a).toRotationMatrix();
}

class AttitudeTracker {
  struct Stamp {double t;Eigen::Matrix3d R;};
  std::deque<Stamp> history_;
  Eigen::Matrix3d R_=Eigen::Matrix3d::Identity();  // IMU -> gravity-aligned local frame (+z up)
  Eigen::Vector3d bg_=Eigen::Vector3d::Zero();
  double last_=-1,seed_time_=-1,tilt_sigma0_=0,bias_sigma_=0;
  bool valid_=false;
public:
  bool valid() const {return valid_;}
  const Eigen::Vector3d &gyro_bias() const {return bg_;}
  double bias_sigma() const {return bias_sigma_;}
  // 1-sigma tilt uncertainty now: seed uncertainty plus gyro-bias drift since the seed.
  double tilt_sigma(double t) const {return tilt_sigma0_+bias_sigma_*std::max(0.0,t-seed_time_);}
  void invalidate() {valid_=false;history_.clear();}
  // R_ItoW at time t, with its gyro bias and the uncertainties of both.
  void seed(double t,const Eigen::Matrix3d &R_ItoW,const Eigen::Vector3d &bg,double tilt_sigma,double bias_sigma) {
    R_=R_ItoW;bg_=bg;seed_time_=last_=t;tilt_sigma0_=tilt_sigma;bias_sigma_=bias_sigma;valid_=true;
    history_.clear();history_.push_back({t,R_});
  }
  void feed(double t,const Eigen::Vector3d &w) {
    if(!valid_) return;
    const double dt=t-last_;
    if(dt<=0) return;
    if(dt>0.05) {invalidate();return;}  // IMU gap: orientation no longer known
    R_=R_*so3_exp((w-bg_)*dt);last_=t;
    history_.push_back({t,R_});
    while(history_.front().t<t-2.0) history_.pop_front();
  }
  // Orientation at IMU-clock time t (nearest sample within 10 ms).
  bool at(double t,Eigen::Matrix3d &R) const {
    if(!valid_ || history_.empty()) return false;
    auto it=std::lower_bound(history_.begin(),history_.end(),t,[](const Stamp &s,double v){return s.t<v;});
    if(it==history_.end()) --it;
    else if(it!=history_.begin() && t-(it-1)->t<it->t-t) --it;
    if(std::abs(it->t-t)>0.01) return false;
    R=it->R;return true;
  }
};

struct FlowGeometry {
  Eigen::Matrix3d R_CtoI=Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_CinI=Eigen::Vector3d::Zero();
  Eigen::Vector3d lidar_origin=Eigen::Vector3d::Zero(),lidar_direction=Eigen::Vector3d(0,0,-1);  // IMU frame
};

struct FlowFrame {
  double t=-1;                    // camera-clock time
  Eigen::Matrix3d R=Eigen::Matrix3d::Identity();  // R_ItoW at that time
  double range=-1;                // measured range along the beam, metres
  std::vector<size_t> ids;        // track ids, ascending
  std::vector<Eigen::Vector2d> xn;// undistorted normalized image coordinates
};

struct FlowVelocity {
  bool ok=false;
  Eigen::Vector3d displacement=Eigen::Vector3d::Zero();  // IMU position b minus a, local frame
  Eigen::Vector3d velocity=Eigen::Vector3d::Zero();      // mean over [a,b]
  int tracks=0,inliers=0;
  double spread=0;       // median horizontal disagreement between tracks, metres
  double height=0;       // IMU height above the floor at b
  const char *reason="";
};

// Floor point seen along a normalized image ray, relative to the IMU, local frame.
inline bool floor_point(const FlowGeometry &g,const Eigen::Matrix3d &R,double range,const Eigen::Vector2d &xn,
                        Eigen::Vector3d &point,double &floor_z) {
  floor_z=(R*(g.lidar_origin+range*g.lidar_direction)).z();   // floor height relative to the IMU (negative)
  const Eigen::Vector3d c=R*g.p_CinI;
  const Eigen::Vector3d ray=R*g.R_CtoI*Eigen::Vector3d(xn.x(),xn.y(),1.0);
  if(ray.z()>-0.3*ray.norm()) return false;                    // not looking down enough
  const double lambda=(floor_z-c.z())/ray.z();
  if(!(lambda>0.05)) return false;
  point=c+lambda*ray;return true;
}

inline double median_of(std::vector<double> v) {
  std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());return v[v.size()/2];
}

inline FlowVelocity flow_range_velocity(const FlowGeometry &g,const FlowFrame &a,const FlowFrame &b,
                                        int min_tracks=15,double max_spread_ratio=0.03) {
  FlowVelocity out;
  const double dt=b.t-a.t;
  if(!(dt>0.02 && dt<0.3)) {out.reason="frame_interval";return out;}
  if(!(a.range>0 && b.range>0)) {out.reason="no_range";return out;}
  if((b.R*g.lidar_direction).z()>-0.8 || (a.R*g.lidar_direction).z()>-0.8) {out.reason="tilt";return out;}
  std::vector<double> dx,dy,dz;
  size_t i=0,j=0;double floor_a=0,floor_b=0;
  while(i<a.ids.size() && j<b.ids.size()) {
    if(a.ids[i]<b.ids[j]) {++i;continue;}
    if(a.ids[i]>b.ids[j]) {++j;continue;}
    Eigen::Vector3d pa,pb;
    if(floor_point(g,a.R,a.range,a.xn[i],pa,floor_a) && floor_point(g,b.R,b.range,b.xn[j],pb,floor_b)) {
      const Eigen::Vector3d d=pa-pb;  // world point = p_a + pa = p_b + pb
      dx.push_back(d.x());dy.push_back(d.y());dz.push_back(d.z());
    }
    ++i;++j;
  }
  out.tracks=int(dx.size());
  if(out.tracks<min_tracks) {out.reason="few_tracks";return out;}
  const Eigen::Vector3d d(median_of(dx),median_of(dy),median_of(dz));
  std::vector<double> error(dx.size());
  for(size_t k=0;k<dx.size();++k) error[k]=std::hypot(dx[k]-d.x(),dy[k]-d.y());
  out.spread=median_of(error);out.height=-floor_b;
  // Tracks on one flat floor agree to within tracking noise (which scales with
  // height) plus a small fraction of the displacement. Points at another height
  // disagree in proportion to the displacement. At least 60 % of the tracks must
  // agree with the median, so a scene split between two heights is refused.
  const double limit=max_spread_ratio/6.0*out.height+0.1*d.head<2>().norm();
  for(double e:error) out.inliers+=e<limit;
  if(out.inliers<min_tracks) {out.reason="few_inliers";return out;}
  if(out.inliers*10<out.tracks*6) {out.reason="tracks_disagree";return out;}
  out.displacement=d;out.velocity=d/dt;out.ok=true;
  return out;
}
