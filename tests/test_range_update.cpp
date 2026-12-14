// Range-to-floor measurement: Jacobians against OpenVINS' own error-state
// perturbation, then plane initialization, correction and surface changes.
#include <cassert>
#include <cmath>
#include <filesystem>
#include <iostream>
#include "range_update.h"
#include "utils/quat_ops.h"

using Eigen::Vector3d;

static double predict(const ov_type::JPLQuat &q,const Vector3d &p,double floor,const Vector3d &l,const Vector3d &u) {
  return range_model(q.Rot(),p,floor,l,u).h;
}

static void check_jacobians() {
  const Vector3d l(0.031,-0.012,-0.024),u=Vector3d(0.05,-0.03,-1).normalized();
  ov_type::JPLQuat q;
  // A tilted, yawed pose: roll/pitch matter to the beam, yaw must not.
  Eigen::Matrix3d R_ItoG=(Eigen::AngleAxisd(0.7,Vector3d::UnitZ())*Eigen::AngleAxisd(0.2,Vector3d::UnitX())
                          *Eigen::AngleAxisd(-0.15,Vector3d::UnitY())).toRotationMatrix();
  q.set_value(ov_core::rot_2_quat(R_ItoG.transpose()));
  const Vector3d p(0.4,-1.1,1.3);const double floor=0.05;
  const RangeModel m=range_model(q.Rot(),p,floor,l,u);
  const double eps=1e-6;
  for(int i=0;i<3;++i) {
    ov_type::JPLQuat a=q,b=q;Eigen::VectorXd dx=Eigen::VectorXd::Zero(3);
    dx(i)=eps;a.update(dx);dx(i)=-eps;b.update(dx);
    const double num=(predict(a,p,floor,l,u)-predict(b,p,floor,l,u))/(2*eps);
    if(std::abs(num-m.H_theta(i))>1e-6) {std::cerr<<"theta "<<i<<' '<<num<<" vs "<<m.H_theta(i)<<'\n';std::exit(1);}
    Vector3d pa=p,pb=p;pa(i)+=eps;pb(i)-=eps;
    const double nump=(predict(q,pa,floor,l,u)-predict(q,pb,floor,l,u))/(2*eps);
    if(std::abs(nump-m.H_p(i))>1e-6) {std::cerr<<"p "<<i<<'\n';std::exit(1);}
  }
  const double numf=(predict(q,p,floor+eps,l,u)-predict(q,p,floor-eps,l,u))/(2*eps);
  assert(std::abs(numf-m.H_floor)<1e-6);
  // Yaw about gravity must not change range: H_theta * (R e3_local) = 0.
  const Vector3d yaw_axis_imu=q.Rot()*Vector3d::UnitZ();
  assert(std::abs(m.H_theta.dot(yaw_axis_imu))<1e-9);
  assert(std::abs(m.H_p(0))<1e-12 && std::abs(m.H_p(1))<1e-12);
}

static std::shared_ptr<ov_msckf::State> level_state(double z) {
  ov_msckf::StateOptions options;
  auto s=std::make_shared<ov_msckf::State>(options);
  Eigen::Matrix<double,16,1> x=Eigen::Matrix<double,16,1>::Zero();
  x(3)=1;x(6)=z;  // identity orientation, IMU +z up, position (0,0,z)
  s->_imu->set_value(x);s->_imu->set_fej(x);
  Eigen::MatrixXd P=Eigen::MatrixXd::Zero(6,6);
  P.block<3,3>(0,0)=0.01*0.01*Eigen::Matrix3d::Identity();P.block<3,3>(3,3)=0.2*0.2*Eigen::Matrix3d::Identity();
  ov_msckf::StateHelper::set_initial_covariance(s,P,{s->_imu->q(),s->_imu->p()});
  return s;
}

int main() {
  check_jacobians();
  const auto dir=std::filesystem::temp_directory_path()/("range-test-"+std::to_string(::getpid()));
  std::filesystem::create_directory(dir);
  RangeConfig cfg;cfg.enabled=true;cfg.offset_in_imu=Vector3d(0.0,0.0,-0.03);cfg.sigma_m=0.03;
  RangeFloorUpdater up;up.configure(cfg,dir);
  auto s=level_state(1.5);
  double t=10;
  auto feed=[&](double r) {RangeSample x;x.t=t;x.range=r;x.strength=1000;x.direct=true;up.feed(x);};

  // First usable sample creates the plane through the measured point.
  feed(1.47);auto r=up.update(s,t,0);
  assert(r.status=="surface_initialized");
  const int base=ov_msckf::StateHelper::get_full_covariance(level_state(0)).rows();
  assert(up.has_surface() && ov_msckf::StateHelper::get_full_covariance(s).rows()==base+1);
  assert(std::abs(r.height-1.47)<1e-9);
  const double floor0=up.surface_z();
  assert(std::abs(floor0-0.0)<1e-9);

  // Unusable samples never update: device invalid, weak, backlog, stale, tilted.
  t+=0.05;{RangeSample x;x.t=t;x.range=0.03;x.strength=4600;x.direct=true;up.feed(x);}
  assert(up.update(s,t,0).status=="no_usable_sample");
  t+=0.05;{RangeSample x;x.t=t;x.range=1.4;x.strength=1000;x.direct=false;up.feed(x);}
  assert(up.update(s,t,0).status=="no_usable_sample");
  t+=0.05;feed(1.47);assert(up.update(s,t+0.05,0).status=="no_usable_sample");

  // The filter drifted up 8 cm; repeated ranges pull height back toward 1.5 m.
  // The floor is correlated with the pose, so check height above the floor.
  Eigen::VectorXd dz=Eigen::VectorXd::Zero(15);dz(5)=0.08;s->_imu->update(dz);
  const double before=s->_imu->pos().z()-up.surface_z();
  for(int k=0;k<10;++k) {t+=0.05;feed(1.47);r=up.update(s,t,0);assert(r.status=="updated" || r.status=="chi2_rejected");}
  const double after=s->_imu->pos().z()-up.surface_z();
  std::cerr<<"height above floor before "<<before<<" after "<<after<<" updates "<<up.updates<<'\n';
  assert(up.updates>0 && std::abs(after-1.5)<std::abs(before-1.5)*0.5);

  // Moving over a 0.75 m table: persistent rejections drop the old plane, then
  // the next sample creates a new one. The pose is not bent to the table.
  const double z_before=s->_imu->pos().z();
  bool changed=false;std::string last_status;
  for(int k=0;k<cfg.surface_change_after+2;++k) {
    t+=0.05;feed(0.72);r=up.update(s,t,0);
    if(changed && last_status=="surface_change") assert(r.status=="surface_reinitialized");
    else if(changed && r.status!="surface_change") assert(r.status=="updated");
    if(r.status=="surface_change") changed=true;
    last_status=r.status;
  }
  assert(changed && up.surface_changes==1 && up.initializations==2 && ov_msckf::StateHelper::get_full_covariance(s).rows()==base+1);
  assert(std::abs(s->_imu->pos().z()-z_before)<1e-9);

  // Beam pointing beyond the tilt limit (60 degrees roll) is skipped.
  Eigen::Matrix<double,16,1> x=s->_imu->value();
  x.head<4>()=ov_core::rot_2_quat(Eigen::AngleAxisd(1.05,Vector3d::UnitX()).toRotationMatrix());
  s->_imu->set_value(x);t+=0.05;feed(1.47);
  assert(up.update(s,t,0).status=="tilt_limit");

  // After a reset the new filter has no plane; samples are retained.
  up.reset();auto fresh=level_state(1.0);t+=0.05;feed(0.97);
  assert(up.update(fresh,t,1).status=="surface_initialized");
  std::filesystem::remove_all(dir);
  std::cout<<"range update tests passed\n";
}
