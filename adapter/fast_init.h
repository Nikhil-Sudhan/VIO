// SPDX-License-Identifier: GPL-3.0-or-later
// Inertial rest detector for fast start-up ("armed at rest, start on movement").
//
// The upstream static initializer needs tracked image features to prove the rig
// is still. A downward camera resting on the floor sees nothing, so the filter
// could not start until the rig was later held still in the air. This detector
// uses only the IMU: while the rig rests it keeps a running average of gravity
// and gyro bias (measured, not assumed); when movement begins it reports the
// rest that just ended, and the filter starts from that instant at zero velocity.
// No OpenVINS types here, so it is testable on its own.
#pragma once
#include <cmath>
#include <cstddef>
#include <deque>
#include <Eigen/Dense>

struct RestDetectorOptions {
  double block_s=0.1;           // statistics block length
  double min_rest_s=0.5;        // rest needed before the detector is armed
  double max_average_s=3.0;     // newest rest used for the gravity/bias averages
  double gyro_sd=0.005;         // rad/s, per-block sample deviation (rest measures ~0.001)
  double accel_sd=0.1;          // m/s^2, per-block sample deviation (rest measures ~0.02-0.05)
  double gyro_mean_step=0.004;  // rad/s, block mean vs running mean
  double accel_mean_step=0.08;  // m/s^2, block mean vs running mean
  double max_gyro_mean=0.05;    // rad/s; a larger mean is rotation, not bias
  double gravity=9.80665;
  double gravity_tolerance=0.6; // m/s^2 allowed |a|-g (accelerometer offset)
};

struct RestResult {
  double t_end=-1;              // IMU-clock time of the last resting sample
  double duration=0;            // seconds averaged
  Eigen::Vector3d gyro=Eigen::Vector3d::Zero(), accel=Eigen::Vector3d::Zero();
};

class RestDetector {
  struct Block {double t0,t1;size_t n;Eigen::Vector3d w,a;};
  RestDetectorOptions o_;
  std::deque<Block> rest_;
  // current block accumulators
  double t0_=-1,t1_=-1;size_t n_=0;
  Eigen::Vector3d sw_=Eigen::Vector3d::Zero(),sa_=Eigen::Vector3d::Zero();
  double sww_=0,saa_=0;
  void start_block() {t0_=t1_=-1;n_=0;sw_.setZero();sa_.setZero();sww_=saa_=0;}
  RestResult average() const {
    RestResult r;if(rest_.empty()) return r;
    size_t n=0;
    for(auto it=rest_.rbegin();it!=rest_.rend() && rest_.back().t1-it->t0<=o_.max_average_s+1e-9;++it) {
      r.gyro+=it->w*double(it->n);r.accel+=it->a*double(it->n);n+=it->n;r.duration=rest_.back().t1-it->t0;
    }
    r.gyro/=double(n);r.accel/=double(n);r.t_end=rest_.back().t1;
    return r;
  }
public:
  explicit RestDetector(RestDetectorOptions o=RestDetectorOptions()) : o_(o) {}
  void reset() {rest_.clear();start_block();}
  double rest_seconds() const {return rest_.empty()?0:rest_.back().t1-rest_.front().t0;}
  bool armed() const {return rest_seconds()>=o_.min_rest_s-1e-9;}
  RestResult current() const {return average();}
  // Feed one IMU sample. Returns true once, when an armed rest has just ended;
  // `ended` then holds the averages of that rest.
  bool feed(double t,const Eigen::Vector3d &w,const Eigen::Vector3d &a,RestResult &ended) {
    if(t1_>=0 && (t<=t1_ || t-t1_>0.05)) reset();  // out-of-order or gap: start over
    if(t0_<0) t0_=t;
    t1_=t;++n_;sw_+=w;sa_+=a;sww_+=w.squaredNorm();saa_+=a.squaredNorm();
    if(t1_-t0_<o_.block_s || n_<8) return false;
    const Eigen::Vector3d wm=sw_/double(n_),am=sa_/double(n_);
    const double wsd=std::sqrt(std::max(0.0,(sww_-double(n_)*wm.squaredNorm())/double(n_-1)));
    const double asd=std::sqrt(std::max(0.0,(saa_-double(n_)*am.squaredNorm())/double(n_-1)));
    bool still=wsd<o_.gyro_sd && asd<o_.accel_sd && wm.norm()<o_.max_gyro_mean
               && std::abs(am.norm()-o_.gravity)<o_.gravity_tolerance;
    const Block block{t0_,t1_,n_,wm,am};
    start_block();
    bool consistent=true;
    if(still && !rest_.empty()) {
      const RestResult r=average();
      consistent=(wm-r.gyro).norm()<o_.gyro_mean_step && (am-r.accel).norm()<o_.accel_mean_step;
    }
    if(still && consistent) {
      rest_.push_back(block);
      while(rest_.back().t1-rest_.front().t0>o_.max_average_s+o_.block_s) rest_.pop_front();
      return false;
    }
    const bool was_armed=armed();
    if(was_armed) ended=average();
    rest_.clear();
    if(still) rest_.push_back(block);  // a new resting pose starts here
    return was_armed;
  }
};
