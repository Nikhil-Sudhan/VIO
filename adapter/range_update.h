// SPDX-License-Identifier: GPL-3.0-or-later
// Downward range finder fused as a range-to-horizontal-plane EKF measurement.
//
// Model (OpenVINS conventions: R = R_GtoI, JPL error R ~ (I - [dtheta]x) R_hat,
// gravity-aligned local frame with +z up):
//   p_L = p_I + R^T l          lidar origin in local frame (l: offset in IMU frame)
//   d   = R^T u                beam direction in local frame (u: unit, IMU frame)
//   N   = e3^T p_L - z_f       lidar height above the plane z = z_f
//   D   = -e3^T d              cosine of beam tilt from straight down
//   h   = N / D                predicted range along the beam
// z_f is one augmented filter variable created from the first usable range,
// so its uncertainty and correlation with the pose are kept by the filter.
// This constrains height and (weakly) roll/pitch only. It does not observe
// horizontal position or yaw, and assumes the beam hits one horizontal surface.
#pragma once
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <Eigen/Dense>
#include <opencv2/core/persistence.hpp>
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/IMU.h"
#include "types/Vec.h"

struct RangeSample { double t=0, range=0, strength=0, temperature=0; bool direct=false; };

struct RangeConfig {
  bool enabled=false;
  std::string source, extrinsics_status="unspecified";
  Eigen::Vector3d offset_in_imu{0,0,0};     // lidar optical origin in IMU frame, metres
  Eigen::Vector3d direction_in_imu{0,0,-1}; // beam direction, IMU frame
  double sigma_m=0.04, min_range_m=0.2, max_range_m=8.0, min_strength=100, max_strength=65534;
  double time_offset_s=0.0;   // measurement time = transmit start - time_offset_s
  double max_sample_age_s=0.015, max_tilt_deg=35, chi2_threshold=6.635;
  int surface_change_after=10;

  static RangeConfig load(const std::string &path) {
    cv::FileStorage fs(path,cv::FileStorage::READ);
    if(!fs.isOpened()) throw std::runtime_error("Cannot open range finder config: "+path);
    RangeConfig c;c.enabled=true;c.source=path;
    auto real=[&](const char *key,double &value) {if(!fs[key].empty()) value=(double)fs[key];};
    auto vec=[&](const char *key,Eigen::Vector3d &value) {
      if(fs[key].empty()) return;
      std::vector<double> v;fs[key]>>v;
      if(v.size()!=3) throw std::runtime_error(std::string("Range config ")+key+" needs three values");
      value=Eigen::Vector3d(v[0],v[1],v[2]);
    };
    vec("offset_in_imu_m",c.offset_in_imu);vec("direction_in_imu",c.direction_in_imu);
    real("sigma_m",c.sigma_m);real("min_range_m",c.min_range_m);real("max_range_m",c.max_range_m);
    real("min_strength",c.min_strength);real("max_strength",c.max_strength);
    real("time_offset_s",c.time_offset_s);real("max_sample_age_s",c.max_sample_age_s);
    real("max_tilt_deg",c.max_tilt_deg);real("chi2_threshold",c.chi2_threshold);
    if(!fs["surface_change_after"].empty()) c.surface_change_after=(int)fs["surface_change_after"];
    if(!fs["extrinsics_status"].empty()) c.extrinsics_status=(std::string)fs["extrinsics_status"];
    if(!fs["enabled"].empty()) c.enabled=(int)fs["enabled"]!=0;
    const double n=c.direction_in_imu.norm();
    if(!(n>0.5 && n<1.5) || !c.offset_in_imu.allFinite() || c.offset_in_imu.norm()>0.5)
      throw std::runtime_error("Implausible range finder extrinsics");
    c.direction_in_imu/=n;
    if(!(c.sigma_m>0.001 && c.min_range_m>0 && c.max_range_m>c.min_range_m && c.max_sample_age_s>0
         && c.max_sample_age_s<=0.1 && c.max_tilt_deg>0 && c.max_tilt_deg<80 && c.chi2_threshold>0
         && c.surface_change_after>=2 && std::abs(c.time_offset_s)<0.2))
      throw std::runtime_error("Range finder config outside supported limits");
    return c;
  }
};

struct RangeModel {
  double h=0, D=0, N=0;
  Eigen::Matrix<double,1,3> H_theta, H_p;
  double H_floor=0;
};

inline Eigen::Matrix3d skew3(const Eigen::Vector3d &w) {
  Eigen::Matrix3d s;s<<0,-w.z(),w.y(), w.z(),0,-w.x(), -w.y(),w.x(),0;return s;
}

// Prediction and Jacobians with respect to the OpenVINS error state.
inline RangeModel range_model(const Eigen::Matrix3d &R_GtoI,const Eigen::Vector3d &p_IinG,double floor_z,
                              const Eigen::Vector3d &l,const Eigen::Vector3d &u) {
  const Eigen::Vector3d e3(0,0,1);
  const Eigen::Matrix3d Rt=R_GtoI.transpose();
  RangeModel m;
  m.N=e3.dot(p_IinG+Rt*l)-floor_z;
  m.D=-e3.dot(Rt*u);
  m.h=m.N/m.D;
  // d(R^T v)/d(theta) = -R^T [v]x
  const Eigen::Matrix<double,1,3> dN_dtheta=-e3.transpose()*Rt*skew3(l);
  const Eigen::Matrix<double,1,3> dD_dtheta=e3.transpose()*Rt*skew3(u);
  m.H_theta=(dN_dtheta-m.h*dD_dtheta)/m.D;
  m.H_p=e3.transpose()/m.D;
  m.H_floor=-1.0/m.D;
  return m;
}

struct RangeResult {
  std::string status="no_config";
  double sample_t=NAN, range=NAN, predicted=NAN, residual=NAN, chi2=NAN, tilt_deg=NAN, height=NAN, floor_std=NAN;
  bool updated=false;
};

class RangeFloorUpdater {
  RangeConfig cfg_;
  std::deque<RangeSample> samples_;
  std::shared_ptr<ov_type::Vec> floor_;
  int consecutive_rejections_=0;
  std::ofstream log_;
public:
  RangeResult last;
  size_t updates=0, rejections=0, surface_changes=0, initializations=0, received=0;
  RangeFloorUpdater() = default;
  void configure(const RangeConfig &cfg,const std::filesystem::path &output) {
    cfg_=cfg;
    if(!cfg_.enabled) return;
    log_.open(output/"range.csv");log_.exceptions(std::ios::failbit|std::ios::badbit);log_<<std::setprecision(17);
    log_<<"t_rel_s,reset_epoch,sample_t_rel_s,range_m,predicted_m,residual_m,chi2,tilt_deg,height_above_surface_m,floor_std_m,status\n";
  }
  bool enabled() const {return cfg_.enabled;}
  bool has_surface() const {return bool(floor_);}
  double surface_z() const {return floor_ ? floor_->value()(0) : NAN;}
  const RangeConfig &config() const {return cfg_;}
  // A new filter instance owns a new state; the old floor variable is gone.
  // Buffered samples are measurements, not state, and stay usable after a reset.
  void reset() {floor_.reset();consecutive_rejections_=0;last=RangeResult{};}

  void feed(RangeSample s) {
    if(!cfg_.enabled) return;
    s.t-=cfg_.time_offset_s;++received;
    if(!samples_.empty() && s.t<=samples_.back().t) throw std::runtime_error("Nonincreasing range finder time");
    samples_.push_back(s);
    while(samples_.size()>2 && samples_.front().t<s.t-1.0) samples_.pop_front();
  }

  bool usable(const RangeSample &s) const {
    return s.direct && std::isfinite(s.range) && s.range>=cfg_.min_range_m && s.range<=cfg_.max_range_m
        && s.strength>=cfg_.min_strength && s.strength<=cfg_.max_strength;
  }

  // Call only when the filter state is initialized and current at time t.
  RangeResult update(const std::shared_ptr<ov_msckf::State> &state,double t,size_t epoch) {
    RangeResult r;
    if(!cfg_.enabled) return last=r;
    const RangeSample *best=nullptr;
    for(const auto &s:samples_)
      if(usable(s) && std::abs(s.t-t)<=cfg_.max_sample_age_s && (!best || std::abs(s.t-t)<std::abs(best->t-t))) best=&s;
    if(!best) {r.status=samples_.empty()?"no_samples":"no_usable_sample";write(t,epoch,r);return last=r;}
    r.sample_t=best->t;r.range=best->range;
    const Eigen::Matrix3d R=state->_imu->Rot();
    const Eigen::Vector3d p=state->_imu->pos(),v=state->_imu->vel();
    const double floor_z=floor_ ? floor_->value()(0) : 0.0;
    RangeModel m=range_model(R,p,floor_z,cfg_.offset_in_imu,cfg_.direction_in_imu);
    r.tilt_deg=std::acos(std::clamp(m.D,-1.0,1.0))*180/M_PI;
    if(m.D<std::cos(cfg_.max_tilt_deg*M_PI/180)) {r.status="tilt_limit";write(t,epoch,r);return last=r;}
    // Height can change between the sample and the state time.
    const double motion=v.norm()*std::abs(best->t-t);
    const double variance=cfg_.sigma_m*cfg_.sigma_m+motion*motion;
    Eigen::MatrixXd Rm=Eigen::MatrixXd::Constant(1,1,variance);
    if(!floor_) {
      floor_=std::make_shared<ov_type::Vec>(1);
      Eigen::VectorXd z(1);z(0)=m.N+floor_z-best->range*m.D;  // plane through the measured point
      floor_->set_value(z);floor_->set_fej(z);
      m=range_model(R,p,z(0),cfg_.offset_in_imu,cfg_.direction_in_imu);
      Eigen::MatrixXd H_R(1,6);H_R<<m.H_theta,m.H_p;
      Eigen::MatrixXd H_L=Eigen::MatrixXd::Constant(1,1,m.H_floor);
      ov_msckf::StateHelper::initialize_invertible(state,floor_,{state->_imu->q(),state->_imu->p()},H_R,H_L,Rm,Eigen::VectorXd::Zero(1));
      ++initializations;consecutive_rejections_=0;
      r.status=surface_changes && last.status=="surface_change" ? "surface_reinitialized" : "surface_initialized";
      finish(state,r,m,best->range);write(t,epoch,r);return last=r;
    }
    std::vector<std::shared_ptr<ov_type::Type>> order{state->_imu->q(),state->_imu->p(),floor_};
    Eigen::MatrixXd H(1,7);H<<m.H_theta,m.H_p,m.H_floor;
    Eigen::VectorXd res(1);res(0)=best->range-m.h;
    const Eigen::MatrixXd P=ov_msckf::StateHelper::get_marginal_covariance(state,order);
    const double S=(H*P*H.transpose())(0,0)+variance;
    r.residual=res(0);r.chi2=res(0)*res(0)/S;r.predicted=m.h;
    if(!std::isfinite(r.chi2) || S<=0) throw std::runtime_error("Invalid range finder innovation");
    if(r.chi2>cfg_.chi2_threshold) {
      ++rejections;
      if(++consecutive_rejections_>=cfg_.surface_change_after) {
        // A persistent, consistent disagreement means the beam is now on a
        // different surface. Drop the old plane rather than bend the pose to it.
        ov_msckf::StateHelper::marginalize(state,floor_);floor_.reset();
        consecutive_rejections_=0;++surface_changes;r.status="surface_change";
      } else r.status="chi2_rejected";
      write(t,epoch,r);return last=r;
    }
    consecutive_rejections_=0;
    ov_msckf::StateHelper::EKFUpdate(state,order,H,res,Rm);
    ++updates;r.updated=true;r.status="updated";
    m=range_model(state->_imu->Rot(),state->_imu->pos(),floor_->value()(0),cfg_.offset_in_imu,cfg_.direction_in_imu);
    finish(state,r,m,best->range);write(t,epoch,r);return last=r;
  }

  void summary(std::ostream &out) const {
    if(!cfg_.enabled) {out<<"range_finder=disabled\n";return;}
    out<<"range_finder=enabled\nrange_config="<<cfg_.source<<"\nrange_extrinsics_status="<<cfg_.extrinsics_status
       <<"\nrange_samples_received="<<received<<"\nrange_updates="<<updates<<"\nrange_chi2_rejections="<<rejections
       <<"\nrange_surface_initializations="<<initializations<<"\nrange_surface_changes="<<surface_changes
       <<"\nrange_scope=vertical/plane constraint only; horizontal position and yaw remain visual-inertial\n";
  }
private:
  void finish(const std::shared_ptr<ov_msckf::State> &state,RangeResult &r,const RangeModel &m,double range) {
    r.height=m.N;r.predicted=m.h;r.residual=range-m.h;
    const auto P=ov_msckf::StateHelper::get_marginal_covariance(state,{floor_});
    r.floor_std=std::sqrt(std::max(0.0,P(0,0)));
  }
  void write(double t,size_t epoch,const RangeResult &r) {
    if(!log_.is_open()) return;
    log_<<t<<','<<epoch<<','<<r.sample_t<<','<<r.range<<','<<r.predicted<<','<<r.residual<<','<<r.chi2<<','
        <<r.tilt_deg<<','<<r.height<<','<<r.floor_std<<','<<r.status<<'\n';
    log_.flush();  // read live by tools/fc_bridge.py
  }
};
