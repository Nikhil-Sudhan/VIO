// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdlib>
#include <deque>
#include <iostream>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <vector>
#include "fast_init.h"
#include "flow_init.h"
#include "utils/helper.h"
#include "utils/quat_ops.h"
#include "range_update.h"
#include "tracking_health.h"
#include "state/StateHelper.h"
#include "state/State.h"
#include "types/Landmark.h"

// A reset starts an independent local coordinate frame. Preserve raw state
// diagnostics, but export usable poses separately with explicit frame epochs.
template<class Manager> class SupervisedVio {
  ov_msckf::VioManagerOptions options_;
  bool aprilgrid_, tag_zupt_, enabled_;
  double max_gap_=1.0, max_depth_=2.0;
  int corners_;
  std::unique_ptr<Manager> manager_;
  std::deque<ov_core::ImuData> history_;
  std::ofstream health_log_, valid_poses_, landmarks_, epochs_;
  std::filesystem::path output_;
  std::map<size_t,Eigen::Vector3d> map_;
  // Fast start (fast_init.h, flow_init.h). Off unless configured.
  //  rest_   : IMU rest detector -> measured gravity direction and gyro bias
  //  att_    : orientation carried forward by the gyro from that rest (or from
  //            the last healthy filter state, or a coarse accelerometer seed)
  //  flow    : velocity from image tracks scaled by the range to the floor
  // The filter starts as soon as orientation and two agreeing flow velocities
  // exist, moving or not.
  bool fast_init_=false;double max_init_disparity_=1.5;
  RestDetector rest_;RestResult rest_ended_;bool rest_pending_=false;
  AttitudeTracker att_;FlowGeometry geometry_;
  Eigen::Vector3d accel_bias_=Eigen::Vector3d::Zero();double accel_bias_sigma_=0.05;
  std::string attitude_source_="none";
  std::deque<RangeSample> ranges_;
  FlowFrame previous_frame_;FlowVelocity previous_flow_;std::deque<FlowFrame> frames_;
  std::ofstream fast_log_,flow_log_;
  bool flow_update_=false;
  double camera_dt() const {return options_.calib_camimu_dt;}
  void seed_from_rest(const RestResult &rest) {
    Eigen::Matrix3d R_GtoI;
    ov_init::InitializerHelper::gram_schmidt(rest.accel/rest.accel.norm(),R_GtoI);
    accel_bias_=rest.accel-R_GtoI*Eigen::Vector3d(0,0,options_.gravity_mag);accel_bias_sigma_=0.03;
    // Mean of >=0.5 s of gyro samples at rest: bias known to ~0.002 rad/s.
    att_.seed(rest.t_end,R_GtoI.transpose(),rest.gyro,0.01,0.002);attitude_source_="imu_rest";
    for(const auto &m:history_) if(m.timestamp>rest.t_end) att_.feed(m.timestamp,m.wm);
  }
  // No rest seen yet (switched on while held): coarse gravity direction from the
  // accelerometer when the last 0.5 s were gentle. Marked with a wide uncertainty.
  void seed_coarse(double now) {
    Eigen::Vector3d a=Eigen::Vector3d::Zero(),w=Eigen::Vector3d::Zero();size_t n=0;double first=now;
    for(const auto &m:history_) if(m.timestamp>now-0.5) {a+=m.am;w+=m.wm;++n;first=std::min(first,m.timestamp);}
    if(n<50 || now-first<0.4) return;
    a/=double(n);w/=double(n);
    double spread=0,turn=0;
    for(const auto &m:history_) if(m.timestamp>now-0.5) {spread+=(m.am-a).squaredNorm();turn=std::max(turn,m.wm.norm());}
    spread=std::sqrt(spread/double(n-1));
    if(spread>0.5 || turn>0.3 || std::abs(a.norm()-options_.gravity_mag)>0.5) return;
    Eigen::Matrix3d R_GtoI;
    ov_init::InitializerHelper::gram_schmidt(a/a.norm(),R_GtoI);
    accel_bias_.setZero();accel_bias_sigma_=0.1;
    // Gyro bias unknown here: zero with the sensor's zero-rate tolerance.
    att_.seed(history_.back().timestamp,R_GtoI.transpose(),Eigen::Vector3d::Zero(),0.05,0.02);attitude_source_="accelerometer_coarse";
  }
  void feed_rest(const ov_core::ImuData &m) {
    if(!fast_init_) return;
    att_.feed(m.timestamp,m.wm);
    if(health.locked) return;
    RestResult ended;
    if(rest_.feed(m.timestamp,m.wm,m.am,ended)) {rest_ended_=ended;rest_pending_=true;seed_from_rest(ended);}
  }
  bool usable(const RangeSample &r) const {
    const auto &c=range.config();
    return c.enabled && r.direct && std::isfinite(r.range) && r.range>=c.min_range_m && r.range<=c.max_range_m
           && r.strength>=c.min_strength && r.strength<=c.max_strength;
  }
  // Range measured within 15 ms of camera-clock time t, or -1.
  double range_at(double t) const {
    double best=0.015,value=-1;
    for(const auto &r:ranges_) {const double d=std::abs(r.t-range.config().time_offset_s-t);if(d<best) {best=d;value=r.range;}}
    return value;
  }
  // Vertical velocity from a straight-line fit of height above the floor over
  // the last 0.3 s of range samples (a two-sample difference is too coarse at
  // the sensor's 1 cm resolution).
  bool climb_rate(double t,double &vz) const {
    double n=0,st=0,sh=0,stt=0,sth=0;
    for(const auto &r:ranges_) {
      const double tr=r.t-range.config().time_offset_s;
      if(tr<t-0.3 || tr>t+0.02) continue;
      Eigen::Matrix3d R;if(!att_.at(tr,R)) continue;
      const double h=-(R*(geometry_.lidar_origin+r.range*geometry_.lidar_direction)).z(),x=tr-t;
      n+=1;st+=x;sh+=h;stt+=x*x;sth+=x*h;
    }
    const double det=n*stt-st*st;
    if(n<15 || det<1e-9) return false;
    vz=(n*sth-st*sh)/det;return true;
  }
  // Range usable for scale: valid readings for the last 0.25 s without a jump.
  // (The first readings after the sensor leaves its blind zone are not reliable.)
  bool range_settled(double t) const {
    int n=0;double low=1e9,high=-1e9;
    for(const auto &r:ranges_) {
      const double tr=r.t-range.config().time_offset_s;
      if(tr<t-0.25 || tr>t+0.02) continue;
      ++n;low=std::min(low,r.range);high=std::max(high,r.range);
    }
    return n>=15 && high-low<0.25;
  }
  FlowFrame observe(const ov_core::CameraData &c) {
    FlowFrame frame;frame.t=c.timestamp;
    manager_->last_tracks(frame.ids,frame.xn);
    frame.range=range_settled(c.timestamp)?range_at(c.timestamp):-1;
    frames_.push_back(frame);
    while(frames_.size()>8) frames_.pop_front();
    return frame;
  }
  void try_flow_start(const ov_core::CameraData &c,FlowFrame frame) {
    const bool oriented=att_.at(c.timestamp+camera_dt(),frame.R);
    FlowVelocity flow;flow.reason="no_orientation";
    if(oriented && previous_frame_.t>=0) flow=flow_range_velocity(geometry_,previous_frame_,frame);
    else if(oriented) flow.reason="first_frame";
    bool started=false;
    if(flow.ok && previous_flow_.ok && (flow.velocity-previous_flow_.velocity).norm()<0.3) {
      Eigen::Vector3d v=flow.velocity;double vz=0;
      const bool fitted=climb_rate(c.timestamp,vz) && std::abs(vz-v.z())<0.5;if(fitted) v.z()=vz;
      const double tilt=att_.tilt_sigma(c.timestamp);
      started=manager_->start_with_state(c.timestamp,frame.R.transpose(),v,att_.gyro_bias(),accel_bias_,
          std::max(0.02,tilt),0.1,fitted?0.1:0.3,std::max(0.003,att_.bias_sigma()),accel_bias_sigma_,"range-scaled image flow");
    }
    fast_log_<<c.timestamp<<','<<epoch<<','<<attitude_source_<<','<<frame.ids.size()<<','<<frame.range<<','<<flow.tracks<<','
             <<flow.inliers<<','<<flow.spread<<','<<flow.height<<','<<flow.velocity.x()<<','<<flow.velocity.y()<<','
             <<flow.velocity.z()<<','<<(flow.ok?"ok":flow.reason)<<','<<started<<'\n';
    previous_frame_=oriented?frame:FlowFrame{};previous_flow_=flow;
  }
  // Range-scaled image flow as a filter measurement: horizontal displacement of
  // the IMU between the two newest camera states. It observes metric horizontal
  // motion even without parallax (hover) and when few tracks survive (fast
  // turns), which the feature updates alone cannot. The same pixels also feed
  // the feature updates, so the noise is deliberately conservative.
  // Returns the number of agreeing tracks used, 0 if no update was applied.
  int flow_update(const std::shared_ptr<ov_msckf::State> &state,double t) {
    const auto b=state->_clones_IMU.find(t);
    if(b==state->_clones_IMU.end() || b==state->_clones_IMU.begin()) return 0;
    const auto a=std::prev(b);
    const FlowFrame *fa=nullptr,*fb=nullptr;
    for(const auto &f:frames_) {if(std::abs(f.t-a->first)<1e-7) fa=&f;if(std::abs(f.t-t)<1e-7) fb=&f;}
    if(!fa || !fb) return 0;
    FlowFrame A=*fa,B=*fb;A.R=a->second->Rot().transpose();B.R=b->second->Rot().transpose();
    const FlowVelocity flow=flow_range_velocity(geometry_,A,B);
    const char *status=flow.ok?"updated":flow.reason;double chi2=std::nan("");
    Eigen::Vector2d residual(std::nan(""),std::nan(""));double sigma=std::nan("");
    if(flow.ok) {
      residual=flow.displacement.head<2>()-(b->second->pos()-a->second->pos()).head<2>();
      sigma=std::max(0.01,0.05*flow.displacement.head<2>().norm())+flow.spread;
      Eigen::MatrixXd H=Eigen::MatrixXd::Zero(2,12);
      H(0,3)=H(1,4)=1;H(0,9)=H(1,10)=-1;  // PoseJPL error state: [theta, p]
      std::vector<std::shared_ptr<ov_type::Type>> order={b->second,a->second};
      const Eigen::MatrixXd P=ov_msckf::StateHelper::get_marginal_covariance(state,order);
      const Eigen::Matrix2d R=sigma*sigma*Eigen::Matrix2d::Identity();
      const Eigen::Matrix2d S=H*P*H.transpose()+R;
      chi2=residual.dot(S.ldlt().solve(residual));
      if(!std::isfinite(chi2) || chi2>13.816) status="chi2_rejected";  // 99.9 %, 2 DOF
      else ov_msckf::StateHelper::EKFUpdate(state,order,H,residual,R);
    }
    flow_log_<<t<<','<<epoch<<','<<flow.tracks<<','<<flow.inliers<<','<<flow.spread<<','<<flow.height<<','
             <<flow.displacement.x()<<','<<flow.displacement.y()<<','<<residual.x()<<','<<residual.y()<<','<<sigma<<','<<chi2<<','<<status<<'\n';
    return std::string(status)=="updated"?flow.inliers:0;
  }
  void apply_limits() {health.max_constraint_gap=max_gap_;health.max_depth_motion=max_depth_;}
  void make_manager() { manager_=std::make_unique<Manager>(options_,aprilgrid_,corners_,tag_zupt_); }
  void save_map() {
    if(map_.empty()) return;
    auto name=output_/("map-epoch-"+std::to_string(epoch)+".ply");
    std::ofstream f(name);f.exceptions(std::ios::failbit|std::ios::badbit);
    f<<"ply\nformat ascii 1.0\ncomment Local sparse landmarks; no loop closure or cross-epoch registration\n"
     <<"element vertex "<<map_.size()<<"\nproperty double x\nproperty double y\nproperty double z\nend_header\n"<<std::setprecision(17);
    for(const auto &item:map_) f<<item.second.x()<<' '<<item.second.y()<<' '<<item.second.z()<<'\n';
  }
public:
  TrackingHealth health;
  RangeFloorUpdater range;
  size_t epoch=0;
  SupervisedVio(ov_msckf::VioManagerOptions options,bool aprilgrid,int corners,bool tag_zupt,
                bool enabled,const std::filesystem::path &output)
      : options_(options),aprilgrid_(aprilgrid),tag_zupt_(tag_zupt),enabled_(enabled),corners_(corners),output_(output) {
    make_manager();
    // Live-only override; replays and tests keep the reviewed 1 s default.
    if(const char *gap=std::getenv("VIO_MAX_VISUAL_GAP_S")) {
      const double value=std::atof(gap);
      if(value>=0.5 && value<=3.0) max_gap_=value;
    }
    if(const char *depth=std::getenv("VIO_MAX_DEPTH_MOTION_S")) {
      const double value=std::atof(depth);
      if(value>=1.0 && value<=8.0) max_depth_=value;
    }
    apply_limits();
    std::cerr<<"[supervisor]: max_visual_gap_s="<<max_gap_<<" max_depth_motion_s="<<max_depth_<<std::endl;
    health_log_.open(output/"tracking.csv");valid_poses_.open(output/"valid-poses.csv");
    landmarks_.open(output/"landmarks.csv");epochs_.open(output/"epochs.csv");
    for(auto *f:{&health_log_,&valid_poses_,&landmarks_,&epochs_}) {f->exceptions(std::ios::failbit|std::ios::badbit);*f<<std::setprecision(17);}
    health_log_<<"t_rel_s,reset_epoch,state,pose_valid,accepted_visual_features,last_visual_age_s,speed_m_s,position_std_m,reason\n";
    valid_poses_<<"t_rel_s,reset_epoch,px,py,pz,qx,qy,qz,qw,vx,vy,vz\n";
    landmarks_<<"t_rel_s,reset_epoch,feature_id,x,y,z\n";
    epochs_<<"reset_epoch,event,t_rel_s,reason\n";
    epochs_<<"0,start,0,initial\n";
  }
  Manager *operator->() {return manager_.get();}
  void configure_range(const RangeConfig &cfg) {range.configure(cfg,output_);}
  void configure_fast_init(bool enabled,bool flow_update=false) {
    fast_init_=enabled;flow_update_=enabled && flow_update && range.config().enabled;max_init_disparity_=options_.init_options.init_max_disparity;
    RestDetectorOptions o;o.gravity=options_.gravity_mag;o.accel_sd=options_.init_options.init_imu_thresh;
    rest_=RestDetector(o);
    const Eigen::VectorXd &e=options_.camera_extrinsics.at(0);  // q_ItoC (JPL), p_IinC
    geometry_.R_CtoI=ov_core::quat_2_Rot(e.block(0,0,4,1)).transpose();
    geometry_.p_CinI=-geometry_.R_CtoI*e.block(4,0,3,1);
    geometry_.lidar_origin=range.config().offset_in_imu;geometry_.lidar_direction=range.config().direction_in_imu;
    if(fast_init_) {
      fast_log_.open(output_/"fast-start.csv");fast_log_.exceptions(std::ios::failbit|std::ios::badbit);
      fast_log_<<std::setprecision(9)<<"t_rel_s,reset_epoch,orientation_source,tracks,range_m,matched_tracks,inlier_tracks,"
               <<"track_spread_m,height_m,vx,vy,vz,flow_status,started\n";
    }
    if(flow_update_) {
      flow_log_.open(output_/"flow-update.csv");flow_log_.exceptions(std::ios::failbit|std::ios::badbit);
      flow_log_<<std::setprecision(9)<<"t_rel_s,reset_epoch,matched_tracks,inlier_tracks,track_spread_m,height_m,dx_m,dy_m,"
               <<"residual_x_m,residual_y_m,sigma_m,chi2,status\n";
    }
    std::cerr<<"[supervisor]: fast_static_init="<<fast_init_<<" range_for_flow="<<range.config().enabled<<" flow_update="<<flow_update_<<std::endl;
  }
  bool armed() const {return fast_init_ && rest_.armed();}
  void feed_measurement_range(const RangeSample &sample) {
    range.feed(sample);
    if(fast_init_ && usable(sample)) {
      ranges_.push_back(sample);
      while(ranges_.front().t<sample.t-1.0) ranges_.pop_front();
    }
  }
  bool enabled() const {return enabled_;}
  void finish() {save_map();}
  std::vector<Eigen::Vector3d> map_points() const {
    std::vector<Eigen::Vector3d> points;points.reserve(map_.size());
    for(const auto &item:map_) points.push_back(item.second);
    return points;
  }
  void feed_measurement_imu(const ov_core::ImuData &m) {
    history_.push_back(m);
    while(!history_.empty() && history_.front().timestamp<m.timestamp-3) history_.pop_front();
    manager_->feed_measurement_imu(m);
    feed_rest(m);
  }
  void feed_measurement_camera(const ov_core::CameraData &c) {
    if(enabled_ && health.lost) {
      save_map();map_.clear();++epoch;
      epochs_<<epoch<<",start,"<<c.timestamp<<",reinitialization\n";
      make_manager();health=TrackingHealth{};apply_limits();range.reset();
      rest_.reset();rest_pending_=false;previous_frame_=FlowFrame{};previous_flow_=FlowVelocity{};frames_.clear();
      for(const auto &m:history_) manager_->feed_measurement_imu(m);
    }
    manager_->feed_measurement_camera(c);
    // Fast start. With a range finder: orientation from the gyro-carried rest and
    // velocity from range-scaled image flow, moving or not. Without one: start at
    // zero velocity the moment an IMU rest ends (images may veto that rest).
    FlowFrame frame;
    if(fast_init_ && range.config().enabled) frame=observe(c);
    if(fast_init_ && manager_->initialized_time()<0) {
      if(range.config().enabled) {
        if(!att_.valid() && !history_.empty()) seed_coarse(history_.back().timestamp);
        try_flow_start(c,frame);
      } else {
        int tracks=0;const double moved=manager_->pending_disparity(tracks);
        if(tracks>=15 && moved>max_init_disparity_) {rest_.reset();rest_pending_=false;}
        if(rest_pending_ && c.timestamp-rest_ended_.t_end<1.0) manager_->start_from_rest(rest_ended_);
      }
      rest_pending_=false;
    }
    const auto s=manager_->get_state();
    const bool current=manager_->initialized_time()>=0 && std::abs(s->_timestamp-c.timestamp)<1e-7;
    double speed=0,stddev=0;bool finite=true;
    // Range-to-floor update at the current camera-time state, before health
    // checks, so speed and uncertainty limits see the corrected estimate.
    if(current && range.enabled() && !health.lost) range.update(s,c.timestamp,epoch);
    int flow_tracks=0;
    if(current && flow_update_ && range.enabled() && !health.lost && !manager_->zero_velocity_update()) flow_tracks=flow_update(s,c.timestamp);
    if(current) {
      auto cov=ov_msckf::StateHelper::get_marginal_covariance(s,{s->_imu});
      finite=s->_imu->pos().allFinite() && s->_imu->vel().allFinite() && s->_imu->Rot().allFinite() && cov.allFinite();
      speed=s->_imu->vel().norm();
      if(cov.rows()!=15 || cov.diagonal().minCoeff()<0) finite=false;
      else stddev=std::sqrt(cov.diagonal().template segment<3>(3).maxCoeff());
    }
    // Constraints counted by the supervisor: feature corrections, plus the tracks
    // behind an accepted flow/range displacement update.
    health.update(c.timestamp,current,current && manager_->zero_velocity_update(),manager_->accepted_visual_features()+size_t(flow_tracks),finite,speed,stddev);
    // Armed at rest: gravity and gyro bias are measured and the filter starts the
    // moment the rig moves. Reported as ready; still no pose is claimed.
    if(!current && !health.lost && armed()) health.state="ready";
    health_log_<<c.timestamp<<','<<epoch<<','<<health.state<<','<<health.valid<<','<<manager_->accepted_visual_features()<<',';
    if(health.last_visual>=0) health_log_<<c.timestamp-health.last_visual;
    health_log_<<','<<speed<<','<<stddev<<','<<health.reason<<'\n';
    health_log_.flush();  // read live by tools/fc_bridge.py
    if(health.lost) {
      if(enabled_) epochs_<<epoch<<",lost,"<<c.timestamp<<','<<health.reason<<'\n';
      return;
    }
    if(!health.valid) return;
    // A healthy, visually corrected filter is the best orientation source; after
    // a later loss the gyro carries it forward for an immediate restart.
    if(fast_init_ && manager_->accepted_visual_features()>0) {
      att_.seed(c.timestamp+camera_dt(),s->_imu->Rot().transpose(),s->_imu->bias_g(),0.02,0.003);
      accel_bias_=s->_imu->bias_a();accel_bias_sigma_=0.05;attitude_source_="filter";
    }
    const auto p=s->_imu->pos(),v=s->_imu->vel();
    Eigen::Quaterniond q(s->_imu->Rot().transpose());q.normalize();
    valid_poses_<<c.timestamp<<','<<epoch<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','<<v.x()<<','<<v.y()<<','<<v.z()<<'\n';
    valid_poses_.flush();  // read live by tools/fc_bridge.py
    // Archive each real filter landmark by stable ID, retaining its latest
    // valid estimate after marginalization. Never merge independent epochs.
    if(manager_->accepted_visual_features()==0) return;
    for(const auto &f:s->_features_SLAM) {
      if((int)f.first<=4*s->_options.max_aruco_features) continue;
      auto lm=f.second;Eigen::Vector3d point=lm->get_xyz(false);
      if(ov_type::LandmarkRepresentation::is_relative_representation(lm->_feat_representation)) {
        auto ext=s->_calib_IMUtoCAM.at(lm->_anchor_cam_id);
        auto anchor=s->_clones_IMU.at(lm->_anchor_clone_timestamp);
        point=anchor->Rot().transpose()*ext->Rot().transpose()*(point-ext->pos())+anchor->pos();
      }
      if(!point.allFinite()) continue;
      map_[f.first]=point;
      landmarks_<<c.timestamp<<','<<epoch<<','<<f.first<<','<<point.x()<<','<<point.y()<<','<<point.z()<<'\n';
    }
  }
};
