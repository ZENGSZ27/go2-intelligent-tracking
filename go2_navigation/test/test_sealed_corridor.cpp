#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <vector>
#include "go2_navigation/sealed_corridor.hpp"
#include "go2_navigation/bypass_prior_guard.hpp"

namespace {
constexpr double rad = 3.14159265358979323846/180.;
std::vector<float> scan(double opening_min, double opening_max, bool pedestrian=false,
                        double yaw=0., bool walls=true) {
  std::vector<float> ranges;
  for (int i=-180; i<180; ++i) {
    const double a=i*rad-yaw, c=std::cos(a), s=std::sin(a);
    double r=14.9;
    if (walls && std::abs(s)>1e-8) r=std::min(r,1.6/std::abs(s));
    if (c>1e-8) {
      const double d=1.15/c, y=d*s;
      if (std::abs(y)<1.6 && (y<=opening_min || y>=opening_max)) r=std::min(r,d);
      if(pedestrian && std::abs(y)<.23) r=std::min(r,d);
    }
    ranges.push_back(static_cast<float>(r));
  }
  return ranges;
}
bool proof(const std::vector<float>& r,double yaw=0.) {
  return go2_navigation::scanProvesSealedCorridor(r,-180.*rad,rad,.15,15.,yaw);
}
}
TEST(SealedCorridorEvidence, ContinuousTransverseFaceBetweenBothBoundaries) {
  EXPECT_TRUE(proof(scan(0.,0.)));
  const auto rotated=scan(0.,0.,false,13.*rad);
  EXPECT_TRUE(proof(rotated,13.*rad));
}
TEST(SealedCorridorEvidence, OpenRouteOrIsolatedPersonDoesNotProveBlockage) {
  EXPECT_FALSE(proof(scan(-2.,2.)));
  EXPECT_FALSE(proof(scan(-2.,2.,true)));
  EXPECT_FALSE(proof(scan(-1.5,-.68)));
  EXPECT_FALSE(proof(scan(.68,1.5)));
  EXPECT_FALSE(proof(scan(0.,0.,false,0.,false)));
}
TEST(SealedCorridorEvidence, MissingOrClippedReturnsNeverProveClosure) {
  for(float bad : {std::numeric_limits<float>::quiet_NaN(),
                   std::numeric_limits<float>::infinity(),15.f,0.f}) {
    auto r=scan(0.,0.); r[180+23]=bad;
    EXPECT_FALSE(proof(r));
  }
}
TEST(SealedCorridorEvidence, SelectedLateralBypassCannotTeachItsOwnApproachDirection) {
  go2_navigation::BypassPriorGuard g;
  ASSERT_TRUE(g.allows(90));
  g.selected(100,true,.20,0.); EXPECT_FALSE(g.allows(115));
  // A frozen axis is not a stop: strict geometry must still distinguish both cases.
  EXPECT_FALSE(proof(scan(-2.,2.,true))); EXPECT_TRUE(proof(scan(0.,0.)));
  g.selected(150,false,0.,0.); EXPECT_FALSE(g.allows(140));EXPECT_TRUE(g.allows(151));
  // Rejected as displacement start even when the end sample is already eligible.
  EXPECT_FALSE(g.allows(149));
  g.selected(180,true,0.,0.); EXPECT_TRUE(g.allows(181)); // speed-only slowdown
  g.selected(200,true,.18,.18); EXPECT_TRUE(g.allows(201)); // requested lateral tracking
}
