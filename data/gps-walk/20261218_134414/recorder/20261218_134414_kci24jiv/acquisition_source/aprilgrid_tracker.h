// Optional single-AprilGrid feature frontend for OpenVINS camera/IMU fusion.
// Supplies 2D corner observations only: no PnP poses or known target geometry.
#pragma once
#include <cmath>
#include <stdexcept>
#include <set>
#include <opencv2/objdetect/aruco_detector.hpp>
#include "core/VioManager.h"
#include "state/State.h"
#include "track/TrackBase.h"
#include "feat/FeatureDatabase.h"
#include "update/UpdaterZeroVelocity.h"
#include "feat/FeatureHelper.h"
#include "state/StateHelper.h"
#include "utils/helper.h"
#include "utils/quat_ops.h"
#include "utils/print.h"
#include "fast_init.h"

class AprilGridTracker : public ov_core::TrackBase {
public:
  AprilGridTracker(std::unordered_map<size_t,std::shared_ptr<ov_core::CamBase>> cameras, int reserved, int corners=4, bool stationarity=false)
      : TrackBase(cameras,36*corners,reserved,false,HistogramMethod::NONE), reserved_(reserved), corners_(corners),
        detector_(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11), parameters()) {
    if(reserved<=36) throw std::runtime_error("AprilGrid needs at least 37 reserved tag IDs");
    if(corners!=1 && corners!=2 && corners!=4) throw std::runtime_error("AprilGrid corners per tag must be 1, 2 or 4");
    if(stationarity) stationarity_db_=std::make_shared<ov_core::FeatureDatabase>();
  }
  std::shared_ptr<ov_core::FeatureDatabase> stationarity_database() const { return stationarity_db_; }
  void feed_new_camera(const ov_core::CameraData &message) override {
    // SLAM consumes its database's observations after each update. Keep a
    // separate, bounded history so the motion veto still has both frames.
    if(stationarity_db_) stationarity_db_->cleanup_measurements(message.timestamp-.5);
    for(size_t k=0;k<message.images.size();++k) {
      const size_t cam=message.sensor_ids.at(k);
      std::lock_guard<std::mutex> feed_lock(mtx_feeds.at(cam));
      const auto &im=message.images.at(k); const auto &mask=message.masks.at(k);
      std::vector<std::vector<cv::Point2f>> corners;
      std::vector<int> tags;
      detector_.detectMarkers(im,corners,tags);
      std::set<int> seen,duplicates;
      for(int tag:tags) if(!seen.insert(tag).second) duplicates.insert(tag);
      std::vector<size_t> ids;
      std::vector<cv::KeyPoint> points;
      for(size_t i=0;i<tags.size();++i) {
        if(tags[i]<0 || tags[i]>=36 || duplicates.count(tags[i]) || corners[i].size()!=4) continue;
        for(size_t n=0;n<corners_;++n) {
          const auto &uv=corners[i][n];
          if(!std::isfinite(uv.x) || !std::isfinite(uv.y) || uv.x<0 || uv.y<0 || uv.x>=im.cols || uv.y>=im.rows) continue;
          if(mask.at<uint8_t>(int(uv.y),int(uv.x))>127) continue;
          const auto norm=camera_calib.at(cam)->undistort_cv(uv);
          const size_t id=size_t(tags[i])+n*reserved_;
          database->update_feature(id,message.timestamp,cam,uv.x,uv.y,norm.x,norm.y);
          if(stationarity_db_) stationarity_db_->update_feature(id,message.timestamp,cam,uv.x,uv.y,norm.x,norm.y);
          ids.push_back(id);points.emplace_back(uv,1.f);
        }
      }
      std::lock_guard<std::mutex> display_lock(mtx_last_vars);
      img_last[cam]=im;img_mask_last[cam]=mask;ids_last[cam]=ids;pts_last[cam]=points;
    }
  }
private:
  static cv::aruco::DetectorParameters parameters() {
    cv::aruco::DetectorParameters p;
    p.markerBorderBits=2;
    p.cornerRefinementMethod=cv::aruco::CORNER_REFINE_SUBPIX;
    return p;
  }
  size_t reserved_;
  size_t corners_;
  std::shared_ptr<ov_core::FeatureDatabase> stationarity_db_;
  cv::aruco::ArucoDetector detector_;
};

class PiVioManager : public ov_msckf::VioManager {
public:
  bool zero_velocity_update() const { return did_zupt_update; }
  // Mean image displacement of the tracks in the (pre-initialization) feature
  // window. `count` is the number of tracks it is based on.
  double pending_disparity(int &count) {
    double mean=0,variance=0;count=0;
    ov_core::FeatureHelper::compute_disparity(trackFEATS->get_feature_database(),mean,variance,count);
    return mean;
  }
  // Latest tracked points of camera 0 as undistorted normalized coordinates,
  // sorted by track id. Read-only copy for the flow/range start (flow_init.h).
  void last_tracks(std::vector<size_t> &ids,std::vector<Eigen::Vector2d> &xn) {
    ids.clear();xn.clear();
    auto all_ids=trackFEATS->get_last_ids();auto all_obs=trackFEATS->get_last_obs();
    if(!all_ids.count(0) || !all_obs.count(0) || all_ids[0].size()!=all_obs[0].size()) return;
    std::vector<std::pair<size_t,Eigen::Vector2d>> rows;
    for(size_t i=0;i<all_ids[0].size();++i) {
      const cv::Point2f n=state->_cam_intrinsics_cameras.at(0)->undistort_cv(all_obs[0][i].pt);
      if(std::isfinite(n.x) && std::isfinite(n.y)) rows.emplace_back(all_ids[0][i],Eigen::Vector2d(n.x,n.y));
    }
    std::sort(rows.begin(),rows.end(),[](const auto &l,const auto &r){return l.first<r.first;});
    for(const auto &r:rows) {ids.push_back(r.first);xn.push_back(r.second);}
  }
  // Start the filter from measured quantities: gravity direction and gyro bias
  // from an IMU rest (fast_init.h), and for a moving start the velocity from
  // range-scaled image flow (flow_init.h). `t` is camera-clock state time.
  // The sigmas are the 1-sigma uncertainties of those measurements.
  bool start_from_rest(const RestResult &rest) {
    if(rest.t_end<0) return false;
    Eigen::Matrix3d R;
    ov_init::InitializerHelper::gram_schmidt(rest.accel/rest.accel.norm(),R);
    const Eigen::Vector3d ba=rest.accel-R*Eigen::Vector3d(0,0,params.gravity_mag);
    return start_with_state(rest.t_end-state->_calib_dt_CAMtoIMU->value()(0),R,Eigen::Vector3d::Zero(),rest.gyro,ba,
                            0.02,0.01,0.01,0.02,0.02,"IMU rest");
  }
  bool start_with_state(double t,const Eigen::Matrix3d &R_GtoI,const Eigen::Vector3d &v,const Eigen::Vector3d &bg,
                        const Eigen::Vector3d &ba,double sigma_q,double sigma_vh,double sigma_vz,double sigma_bg,
                        double sigma_ba,const char *source) {
    if(is_initialized_vio || thread_init_running || thread_init_success || t<=0) return false;
    const Eigen::Vector4d q=ov_core::rot_2_quat(R_GtoI);
    Eigen::VectorXd value=Eigen::VectorXd::Zero(16);
    value.block(0,0,4,1)=q;
    value.block(7,0,3,1)=v;
    value.block(10,0,3,1)=bg;
    value.block(13,0,3,1)=ba;
    state->_imu->set_value(value);state->_imu->set_fej(value);
    Eigen::MatrixXd covariance=Eigen::MatrixXd::Zero(state->_imu->size(),state->_imu->size());
    covariance.block(0,0,3,3)=std::pow(sigma_q,2)*Eigen::Matrix3d::Identity();
    covariance.block(3,3,3,3)=std::pow(0.05,2)*Eigen::Matrix3d::Identity();
    covariance.block(6,6,3,3)=Eigen::Vector3d(sigma_vh*sigma_vh,sigma_vh*sigma_vh,sigma_vz*sigma_vz).asDiagonal();
    covariance.block(9,9,3,3)=std::pow(sigma_bg,2)*Eigen::Matrix3d::Identity();
    covariance.block(12,12,3,3)=std::pow(sigma_ba,2)*Eigen::Matrix3d::Identity();
    std::vector<std::shared_ptr<ov_type::Type>> order={state->_imu};
    ov_msckf::StateHelper::set_initial_covariance(state,covariance,order);
    state->_timestamp=t;startup_time=t;
    trackFEATS->get_feature_database()->cleanup_measurements(t);
    trackFEATS->set_num_features(std::floor((double)params.num_pts/(double)params.state_options.num_cameras));
    if(trackARUCO!=nullptr) trackARUCO->get_feature_database()->cleanup_measurements(t);
    is_initialized_vio=true;thread_init_success=true;
    if(v.norm()>params.zupt_max_velocity) has_moved_since_zupt=true;
    PRINT_INFO(GREEN "[fast-init]: started from %s at t=%.3f | v = %.3f,%.3f,%.3f | bg = %.4f,%.4f,%.4f | ba = %.4f,%.4f,%.4f\n" RESET,
               source,t,v(0),v(1),v(2),bg(0),bg(1),bg(2),ba(0),ba(1),ba(2));
    return true;
  }
  PiVioManager(ov_msckf::VioManagerOptions &options, bool aprilgrid=false, int corners=4, bool tag_zupt=false)
      : ov_msckf::VioManager(options) {
    if(aprilgrid) {
      if(options.state_options.num_cameras!=1 || options.use_aruco)
        throw std::runtime_error("AprilGrid frontend requires one camera and use_aruco=false");
      trackARUCO=std::make_shared<AprilGridTracker>(state->_cam_intrinsics_cameras,state->_options.max_aruco_features,corners,tag_zupt);
    }
    if(tag_zupt) {
      if(!aprilgrid || !params.try_zupt || params.zupt_visual_veto_px<=0 || params.zupt_max_disparity!=0)
        throw std::runtime_error("Tag ZUPT veto needs AprilGrid, inertial ZUPT and a positive veto threshold without visual override");
      // Only the source of image displacement changes. This still requires
      // the unchanged inertial consistency test; target poses are never used.
      updaterZUPT=std::make_shared<ov_msckf::UpdaterZeroVelocity>(params.zupt_options,params.imu_noises,
          std::static_pointer_cast<AprilGridTracker>(trackARUCO)->stationarity_database(),propagator,params.gravity_mag,params.zupt_max_velocity,
          params.zupt_noise_multiplier,params.zupt_max_disparity,params.zupt_visual_veto_px);
    }
  }
};
