// Fast start building blocks: IMU rest detector, gyro-carried orientation and
// range-scaled image flow. Synthetic geometry with known answers.
#include "../adapter/fast_init.h"
#include "../adapter/flow_init.h"
#include <cassert>
#include <iostream>
#include <random>
int main() {
  std::mt19937 rng(7);std::normal_distribution<double> n(0,1);
  const Eigen::Vector3d bias(0.006,-0.008,0.0003),gravity(0.1,-0.05,10.05);
  auto rest=[&](RestDetector &d,double t0,double t1,RestResult &ended) {
    bool fired=false;
    for(double t=t0;t<t1;t+=1/204.0)
      fired|=d.feed(t,bias+0.0009*Eigen::Vector3d(n(rng),n(rng),n(rng)),gravity+0.012*Eigen::Vector3d(n(rng),n(rng),n(rng)),ended);
    return fired;
  };
  {  // Rest arms after 0.5 s; movement reports the measured rest once.
    RestDetector d;RestResult ended;
    assert(!rest(d,0,0.4,ended) && !d.armed());
    assert(!rest(d,0.4,3.0,ended) && d.armed());
    bool fired=false;double t=3.0;
    for(;t<3.4 && !fired;t+=1/204.0) fired=d.feed(t,bias+Eigen::Vector3d(0.4,0,0),gravity+Eigen::Vector3d(0,1.0*std::sin(40*t),0),ended);
    assert(fired && !d.armed());
    assert(t<3.25);                                    // detected within 0.25 s
    assert((ended.gyro-bias).norm()<3e-4 && (ended.accel-gravity).norm()<5e-3);
    assert(ended.t_end>2.8 && ended.t_end<=3.0 && ended.duration>2.0);
  }
  {  // Steady rotation is not rest, whatever its noise.
    RestDetector d;RestResult ended;
    for(double t=0;t<2;t+=1/204.0) assert(!d.feed(t,Eigen::Vector3d(0.2,0,0),gravity,ended));
    assert(!d.armed());
  }
  {  // A sample gap discards the rest instead of bridging it.
    RestDetector d;RestResult ended;
    rest(d,0,1.0,ended);assert(d.armed());
    assert(!d.feed(1.5,bias,gravity,ended) && !d.armed());
  }
  {  // A slow re-pose (new resting attitude) ends the first rest.
    RestDetector d;RestResult ended;
    rest(d,0,1.0,ended);
    bool fired=false;
    for(double t=1.0;t<1.6;t+=1/204.0) fired|=d.feed(t,bias,gravity+Eigen::Vector3d(0.5,0,0),ended);
    assert(fired && (ended.accel-gravity).norm()<5e-3);
  }
  // Orientation carried by the gyro: 0.5 rad/s about x for 1 s.
  AttitudeTracker att;
  att.seed(0,Eigen::Matrix3d::Identity(),bias,0.01,0.002);
  for(int i=1;i<=200;++i) att.feed(i*0.005,bias+Eigen::Vector3d(0.5,0,0));
  Eigen::Matrix3d R;assert(att.at(1.0,R));
  assert((R-so3_exp(Eigen::Vector3d(0.5,0,0))).norm()<1e-9);
  assert(!att.at(1.5,R));                              // no extrapolation
  assert(std::abs(att.tilt_sigma(1.0)-0.012)<1e-12);
  att.feed(2.0,bias);assert(!att.valid());             // gap invalidates

  // Flow geometry: downward camera, lidar beside it, tilted and turning rig.
  FlowGeometry g;
  g.R_CtoI<<0,-1,0, -1,0,0, 0,0,-1;g.p_CinI=Eigen::Vector3d(0.005,-0.026,0);
  g.lidar_origin=Eigen::Vector3d(0,0.0204,-0.004);
  auto frame=[&](double t,const Eigen::Matrix3d &R_ItoW,const Eigen::Vector3d &p,const std::vector<Eigen::Vector3d> &pts,double px_noise) {
    FlowFrame f;f.t=t;f.R=R_ItoW;
    const Eigen::Vector3d o=p+R_ItoW*g.lidar_origin,dir=R_ItoW*g.lidar_direction;
    f.range=-o.z()/dir.z();                           // floor at z=0
    for(size_t k=0;k<pts.size();++k) {
      const Eigen::Vector3d c=g.R_CtoI.transpose()*(R_ItoW.transpose()*(pts[k]-p)-g.p_CinI);
      if(c.z()<=0) continue;
      f.ids.push_back(k);f.xn.emplace_back(c.x()/c.z()+px_noise*n(rng)/650,c.y()/c.z()+px_noise*n(rng)/650);
    }
    return f;
  };
  std::vector<Eigen::Vector3d> floor;
  std::uniform_real_distribution<double> u(-0.35,0.35);
  for(int k=0;k<60;++k) floor.emplace_back(u(rng),u(rng),0);
  const Eigen::Matrix3d Ra=so3_exp(Eigen::Vector3d(0.15,-0.1,0.3)),Rb=Ra*so3_exp(Eigen::Vector3d(0.04,-0.03,0.05));
  const Eigen::Vector3d pa(0,0,0.9),pb(0.031,-0.018,0.912);
  FlowVelocity v=flow_range_velocity(g,frame(1.00,Ra,pa,floor,0),frame(1.05,Rb,pb,floor,0));
  assert(v.ok && (v.displacement-(pb-pa)).norm()<1e-9 && std::abs(v.height-0.912)<1e-9);
  assert((v.velocity-(pb-pa)/0.05).norm()<1e-6);
  v=flow_range_velocity(g,frame(1.00,Ra,pa,floor,0.3),frame(1.05,Rb,pb,floor,0.3));
  assert(v.ok && (v.displacement-(pb-pa)).head<2>().norm()<0.001);  // 0.3 px noise -> <1 mm
  // Half of the scene 40 cm above the floor (furniture): tracks disagree.
  std::vector<Eigen::Vector3d> mixed=floor;
  for(size_t k=0;k<mixed.size();k+=2) mixed[k].z()=0.4;
  v=flow_range_velocity(g,frame(1.00,Ra,pa,mixed,0),frame(1.05,Rb,pb,mixed,0));
  assert(!v.ok);
  // A few objects above the floor are outvoted by the median.
  mixed=floor;for(size_t k=0;k<6;++k) mixed[k].z()=0.4;
  v=flow_range_velocity(g,frame(1.00,Ra,pa,mixed,0),frame(1.05,Rb,pb,mixed,0));
  assert(v.ok && (v.displacement-(pb-pa)).head<2>().norm()<0.002);
  // Missing range, too few tracks, excessive tilt: no result.
  FlowFrame a=frame(1.00,Ra,pa,floor,0),b=frame(1.05,Rb,pb,floor,0);
  b.range=-1;assert(!flow_range_velocity(g,a,b).ok);
  std::vector<Eigen::Vector3d> few(floor.begin(),floor.begin()+10);
  assert(!flow_range_velocity(g,frame(1.00,Ra,pa,few,0),frame(1.05,Rb,pb,few,0)).ok);
  const Eigen::Matrix3d steep=so3_exp(Eigen::Vector3d(0.8,0,0));
  assert(!flow_range_velocity(g,frame(1.00,steep,pa,floor,0),frame(1.05,steep,pb,floor,0)).ok);
  std::cout<<"fast start tests passed\n";
}
