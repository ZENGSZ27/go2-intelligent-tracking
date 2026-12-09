#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "go2_navigation/barrier_cloud_witness.hpp"
using namespace go2_navigation;
namespace {
const BarrierPlaneSeed seed{2.5,-.4,.31};
BarrierCloudFrame frame(int k,bool far) {
  BarrierCloudFrame f; f.stamp_ns=(k+1)*100000000LL; f.now_ns=f.stamp_ns+2000000LL;
  const double c=std::cos(seed.heading),s=std::sin(seed.heading);
  f.sensor={seed.x-1.35*c,seed.y-1.35*s,.19};
  f.robot_x=f.sensor.x-.20*c; f.robot_y=f.sensor.y-.20*s; f.robot_yaw=seed.heading;
  for(int j=-15;j<=15;++j)for(double z:{.10,.20}) {
    const double y=j*.029; BarrierPoint3 p{seed.x-s*y,seed.y+c*y,z};
    if(far)p={f.sensor.x+1.7*(p.x-f.sensor.x),f.sensor.y+1.7*(p.y-f.sensor.y),f.sensor.z+1.7*(p.z-f.sensor.z)};
    f.points.push_back(p);
  }
  return f;
}
void arm(BarrierCloudWitness& w) {
  EXPECT_FALSE(w.observeClosed(frame(0,false),seed)); EXPECT_FALSE(w.observeClosed(frame(1,false),seed));
  ASSERT_TRUE(w.observeClosed(frame(2,false),seed)); ASSERT_TRUE(w.armed());
}
}
TEST(BarrierCloudWitnessTest, FreshFiniteRaysAcrossFrozenLowSurfaceRequired) {
  BarrierCloudWitness w;arm(w);
  EXPECT_FALSE(w.observeOpen(frame(3,true))); EXPECT_FALSE(w.observeOpen(frame(4,true))); EXPECT_TRUE(w.observeOpen(frame(5,true)));
}
TEST(BarrierCloudWitnessTest, PartialBarrierAndUnknownStripeForbidRelease) {
  BarrierCloudWitness w;arm(w);
  for(int i=3;i<8;++i){auto f=frame(i,true);auto q=frame(i,false);f.points.push_back(q.points[25]);EXPECT_FALSE(w.observeOpen(f));}
  for(int i=8;i<14;++i){auto f=frame(i,true);f.points.erase(f.points.begin()+12,f.points.begin()+38);EXPECT_FALSE(w.observeOpen(f));}
}
TEST(BarrierCloudWitnessTest, OverheadOrOneHeightDoesNotWitnessOpening) {
  BarrierCloudWitness w;arm(w);
  for(int i=3;i<7;++i){auto f=frame(i,true);for(auto& p:f.points)p.z+=.70;EXPECT_FALSE(w.observeOpen(f));}
  for(int i=7;i<12;++i){auto f=frame(i,true);for(std::size_t k=0;k<f.points.size();k+=2) f.points[k].x=std::numeric_limits<double>::infinity();EXPECT_FALSE(w.observeOpen(f));}
}
TEST(BarrierCloudWitnessTest, DuplicateStaleOrChangedPoseCannotCompleteWitness) {
  BarrierCloudWitness w;arm(w);EXPECT_FALSE(w.observeOpen(frame(3,true)));
  EXPECT_FALSE(w.observeOpen(frame(3,true))); EXPECT_FALSE(w.observeOpen(frame(4,true)));
  for(int i=5;i<9;++i){auto f=frame(i,true);f.now_ns+=1000000000LL;EXPECT_FALSE(w.observeOpen(f));}
  for(int i=9;i<13;++i){auto f=frame(i,true);f.robot_yaw+=.1;EXPECT_FALSE(w.observeOpen(f));}
  EXPECT_TRUE(w.armed());w.noteMissing(); EXPECT_FALSE(w.observeOpen(frame(13,true)));
  w.reset();EXPECT_FALSE(w.armed());EXPECT_FALSE(w.observeOpen(frame(14,true)));
}
TEST(BarrierCloudWitnessTest, PartialClosedBaselineAndMovingEnrollmentRejected) {
  BarrierCloudWitness w;
  for(int i=0;i<6;++i){auto f=frame(i,false);f.points.erase(f.points.begin(),f.points.begin()+20);EXPECT_FALSE(w.observeClosed(f,seed));}
  for(int i=6;i<12;++i){auto f=frame(i,false);f.robot_x+=i*.03;EXPECT_FALSE(w.observeClosed(f,seed));}
}
TEST(BarrierCloudWitnessTest, ReportsReleaseRejectionsWithoutChangingDecision) {
  BarrierCloudWitness w; arm(w);
  EXPECT_FALSE(w.observeOpen(frame(2,true))); EXPECT_EQ(1u,w.stats().bad_stamp);
  auto moved=frame(3,true); moved.robot_x+=.10;
  EXPECT_FALSE(w.observeOpen(moved)); EXPECT_EQ(1u,w.stats().pose_changed);
  EXPECT_FALSE(w.observeOpen(frame(4,false))); EXPECT_EQ(1u,w.stats().near_veto);
  auto partial=frame(5,true);partial.points.resize(6);
  EXPECT_FALSE(w.observeOpen(partial)); EXPECT_EQ(1u,w.stats().no_match);
  EXPECT_TRUE(std::isfinite(w.stats().unmatched_y)); EXPECT_EQ(6u,w.stats().far_hits);
  EXPECT_FALSE(w.observeOpen(frame(6,true))); EXPECT_EQ(1u,w.stats().clear_run);
  w.noteMissing(); EXPECT_EQ(0u,w.stats().clear_run); EXPECT_EQ(1u,w.stats().missing);
  EXPECT_TRUE(w.armed()); w.reset(); EXPECT_EQ(0u,w.stats().open_calls);
}

namespace {
BarrierPoint3 local(double x,double y,double z) {
  const double c=std::cos(seed.heading),s=std::sin(seed.heading);
  return {seed.x+c*x-s*y,seed.y+s*x+c*y,z};
}
BarrierCloudFrame floorCase(int k,bool closed,int mode=0) {
  auto f=frame(k,!closed);
  // This additional enrolled low cell is >4cm from both ordinary layers.
  constexpr double low=.038; const double depth=1.35*low/(.19-low);
  f.points.push_back(closed ? local(0.,.11,low) :
                      local(depth,.11*(1.+depth/1.35),mode==4 ? .045 : 0.));
  if(mode!=1)for(double sign:{-1.,1.})for(double x:{-.2,.05,.4,.6,.9})for(double y:{.76,.84,.92}){
    if(mode==2&&sign<0)continue;
    f.points.push_back(local(x,sign*y,mode==3 ? .014*x : 0.));
  }
  if(mode==5) f.points.push_back(local(-.08,.03,.11));
  if(mode==6) f.points[62].x=std::numeric_limits<double>::infinity();
  if(mode==7) f.points[62].z=.75;
  return f;
}
}
TEST(BarrierCloudWitnessTest, IndependentFloorRayCanWitnessOldLowCellButCannotClearOtherObstacles) {
  for(int mode=0;mode<=7;++mode){
    BarrierCloudWitness w;
    for(int i=0;i<3;++i)w.observeClosed(floorCase(i,true),seed);
    ASSERT_TRUE(w.armed())<<mode;
    for(int i=3;i<6;++i) EXPECT_EQ(mode==0 && i==5,w.observeOpen(floorCase(i,false,mode)))<<mode;
  }
}

TEST(BarrierCloudWitnessTest, TriangularIndependentSupportRequiresPerEndpointInterpolation) {
  for(bool outside:{false,true}){
    BarrierCloudWitness w;for(int i=0;i<3;++i)w.observeClosed(floorCase(i,true),seed);
    ASSERT_TRUE(w.armed());
    for(int k=3;k<6;++k){
      auto f=floorCase(k,false,1); // no flank supports yet
      for(int j=0;j<8;++j)for(double x:{-.22,-.12}){
        f.points.push_back(local(x,.75+.012*j,0));f.points.push_back(local(x,-.75-.012*j,0));}
      for(int j=0;j<10;++j)f.points.push_back(local(outside ? .40+.003*j : .99+.009*j,-.80-.003*j,0));
      EXPECT_EQ(!outside && k==5,w.observeOpen(f))<<outside;
    }
  }
}
