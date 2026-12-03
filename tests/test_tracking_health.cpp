#include "../adapter/tracking_health.h"
#include <cassert>
#include <limits>
int main() {
  TrackingHealth h;
  h.update(0,false,false,0,true,0,0);assert(!h.valid && h.state=="initializing");
  for(int i=1;i<=100;++i) h.update(i*.05,true,true,0,true,0,.1);
  assert(!h.valid && h.state=="ready"); // ZUPT alone is not a 3D map.
  h.update(5.05,true,false,4,true,.1,.1);assert(!h.valid);
  h.update(5.1,true,false,4,true,.1,.1);assert(h.valid);
  for(int i=103;i<200;++i) h.update(i*.05,true,true,0,true,0,.1);
  h.update(10,true,false,0,true,.1,.1);assert(h.valid); // No false loss after a long rest.
  h.update(11.1,true,false,0,true,.1,.1);assert(h.lost && !h.valid);
  TrackingHealth longer;longer.max_constraint_gap=2.0;
  longer.update(0,true,false,4,true,.1,.1);longer.update(.05,true,false,4,true,.1,.1);assert(longer.valid);
  longer.update(1.5,true,false,0,true,.1,.1);assert(longer.valid); // Within the configured 2 s gap.
  longer.update(2.1,true,false,0,true,.1,.1);assert(longer.lost && longer.reason=="visual_corrections_expired");
  TrackingHealth slow;slow.max_depth_motion=4.0;
  for(int i=0;i<60;++i) slow.update(i*.05,true,false,0,true,.1,.1);
  assert(!slow.lost && slow.state=="initializing_depth"); // 3 s is within a 4 s budget.
  for(int i=60;i<85;++i) slow.update(i*.05,true,false,0,true,.1,.1);
  assert(slow.lost && slow.reason=="depth_initialization_timeout");
  TrackingHealth depth;
  for(int i=0;i<60;++i) depth.update(i*.05,true,false,0,true,.1,.1);
  assert(depth.lost && depth.reason=="depth_initialization_timeout");
  TrackingHealth fast;fast.update(0,true,false,100,true,2.1,.1);assert(fast.lost);
  TrackingHealth uncertain;uncertain.update(0,true,false,100,true,0,1.1);assert(uncertain.lost);
  TrackingHealth bad;bad.update(0,true,true,100,true,std::numeric_limits<double>::quiet_NaN(),.1);assert(bad.lost);
}
