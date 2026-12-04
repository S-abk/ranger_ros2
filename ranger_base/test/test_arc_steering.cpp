// Copyright 2026 ranger_ros2 contributors
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the ranger_ros2 contributors nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// The arc steering choice of CommandFromTwist: by default an arc sends what it always sent; with
// arc_inner_angle it sends the inner wheels' angle for the commanded radius, and nothing else
// about the command changes. Also the condition under which the node warns that the bound or the
// clamp widens an arc (CheckArcRadiusLimit).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#include "ranger_base/motion_logic.hpp"
#include "ranger_base/ranger_params.hpp"

namespace ml = westonrobot::motion_logic;

namespace
{

const ml::Limits kV3 = ml::LimitsFromParams<westonrobot::RangerMiniV3Params>(false);
const ml::Limits kV2 = ml::LimitsFromParams<westonrobot::RangerMiniV2Params>(false);
const ml::Limits kV1 = ml::LimitsFromParams<westonrobot::RangerMiniV1Params>(true);
const ml::Limits kRanger = ml::LimitsFromParams<westonrobot::RangerParams>(false);
const ml::ZeroCommandPolicy kDefaultZero{false, 0, 0.0};

const std::map<std::string, ml::Limits> & AllLimits()
{
  static const std::map<std::string, ml::Limits> all = {
    {"v1", kV1}, {"v2", kV2}, {"v3", kV3}, {"ranger", kRanger}};
  return all;
}

bool SameBits(double a, double b)
{
  return std::memcmp(&a, &b, sizeof(double)) == 0;
}

// The value as it lands in the CAN frame (the SDK multiplies the float by 1000 and casts).
int Encode(double value)
{
  return static_cast<int16_t>(static_cast<float>(value) * 1000.0f);
}

// First form: the inner wheels' angle for a turn centre at `radius` from the base centre, with
// all four wheels steered symmetrically (front and rear opposite).
double InnerFromRadius(double radius, const ml::Limits & limits)
{
  return std::atan((limits.wheelbase / 2.0) / (radius - limits.track / 2.0));
}

// Second form: the conversion from the central angle to the inner one that the vendor's driver
// applied before sending, written as it was there.
double VendorCentralToInner(double angle, const ml::Limits & limits)
{
  const double phi = std::abs(angle);
  const double phi_i = std::atan(
    limits.wheelbase * std::sin(phi) /
    (limits.wheelbase * std::cos(phi) - limits.track * std::sin(phi)));
  return angle >= 0 ? phi_i : -phi_i;
}

// The arc bound and clamp that apply today, applied to a non-negative angle.
double BoundAndClamp(double angle, const ml::Limits & limits, bool * clamped)
{
  angle = std::min(angle, ml::kMaxArcInnerAngle);
  *clamped = angle > limits.max_steer_angle_ackermann;
  return std::min(angle, limits.max_steer_angle_ackermann);
}

std::vector<double> GridValues()
{
  return {-10.0, -1.5, -0.3, -0.08, -0.05, -1e-6, -1e-7, -1e-9, -0.0, 0.0, 1e-9, 1e-7, 1e-6, 0.05,
    0.08, 0.3, 1.5, 10.0};
}

std::vector<ml::ZeroCommandPolicy> Policies()
{
  return {kDefaultZero, {true, ml::kModeOblique, 1.569}, {true, ml::kModeSpin, 0.935},
    {true, ml::kModeAckermann, 0.0}};
}

bool IsArc(const ml::MotionCommand & c, double vy, double wz)
{
  return c.valid && vy == 0.0 && c.mode == ml::kModeAckermann &&
         std::abs(wz) >= ml::kMinAngularForArc;
}

double ParseDouble(const std::string & cell)
{
  return std::strtod(cell.c_str(), nullptr);   // hex floats ("0x1.8p-3") parse exactly
}

}  // namespace

// The default argument is the earlier behaviour, bit for bit, for every twist and policy.
TEST(ArcSteering, DefaultIsExplicitlyOff)
{
  for (const auto & entry : AllLimits()) {
    for (const auto & policy : Policies()) {
      for (double vx : GridValues()) {
        for (double vy : GridValues()) {
          for (double wz : GridValues()) {
            const ml::MotionCommand a = ml::CommandFromTwist(vx, vy, wz, entry.second, policy);
            const ml::MotionCommand b =
              ml::CommandFromTwist(vx, vy, wz, entry.second, policy, false);
            ASSERT_EQ(a.valid, b.valid);
            ASSERT_EQ(a.mode, b.mode);
            ASSERT_TRUE(SameBits(a.speed, b.speed));
            ASSERT_TRUE(SameBits(a.steering, b.steering));
            ASSERT_TRUE(SameBits(a.angular, b.angular));
            ASSERT_EQ(a.dropped, b.dropped);
            ASSERT_EQ(a.steering_clamped, b.steering_clamped);
          }
        }
      }
    }
  }
}

// With the parameter off, every command equals the one the function gave before the parameter
// existed. The fixture holds that function's outputs (commit 872831a, default zero policy) as
// exact hex floats; the arc values come from atan, so they assume the same math library.
TEST(ArcSteering, DefaultEqualsTheEarlierFunction)
{
  const std::string path = std::string(COMMAND_FIXTURE_DIR) + "/command_from_twist.csv";
  std::ifstream in(path);
  ASSERT_TRUE(in.good()) << "cannot open " << path;
  std::string line;
  int rows = 0;
  int arcs = 0;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::vector<std::string> cells;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) {
      cells.push_back(cell);
    }
    ASSERT_EQ(cells.size(), 11u) << line;
    if (cells[0] == "model") {
      continue;   // header
    }
    const auto it = AllLimits().find(cells[0]);
    ASSERT_NE(it, AllLimits().end()) << line;
    const double vx = ParseDouble(cells[1]);
    const double vy = ParseDouble(cells[2]);
    const double wz = ParseDouble(cells[3]);
    const ml::MotionCommand c = ml::CommandFromTwist(vx, vy, wz, it->second, kDefaultZero);
    SCOPED_TRACE(line);
    EXPECT_EQ(c.valid, cells[4] == "1");
    EXPECT_EQ(static_cast<int>(c.mode), std::stoi(cells[5]));
    EXPECT_TRUE(SameBits(c.speed, ParseDouble(cells[6])));
    EXPECT_TRUE(SameBits(c.steering, ParseDouble(cells[7])));
    EXPECT_TRUE(SameBits(c.angular, ParseDouble(cells[8])));
    EXPECT_EQ(static_cast<int>(c.dropped), std::stoi(cells[9]));
    EXPECT_EQ(c.steering_clamped, cells[10] == "1");
    arcs += IsArc(c, vy, wz) ? 1 : 0;
    ++rows;
  }
  EXPECT_GT(rows, 500);
  EXPECT_GT(arcs, 100);
}

// With the parameter on, only the steering of an arc changes; mode, speed, spin rate, dropped
// components, the straight and spin cases and the sideways and diagonal cases are unchanged.
TEST(ArcSteering, OnlyTheArcSteeringChanges)
{
  int arcs = 0;
  for (const auto & entry : AllLimits()) {
    for (const auto & policy : Policies()) {
      for (double vx : GridValues()) {
        for (double vy : GridValues()) {
          for (double wz : GridValues()) {
            SCOPED_TRACE(::testing::Message() << entry.first << " (" << vx << ", " << vy <<
              ", " << wz << ")");
            const ml::MotionCommand off =
              ml::CommandFromTwist(vx, vy, wz, entry.second, policy, false);
            const ml::MotionCommand on =
              ml::CommandFromTwist(vx, vy, wz, entry.second, policy, true);
            ASSERT_EQ(on.valid, off.valid);
            ASSERT_EQ(on.mode, off.mode);
            ASSERT_TRUE(SameBits(on.speed, off.speed));
            ASSERT_TRUE(SameBits(on.angular, off.angular));
            ASSERT_EQ(on.dropped, off.dropped);
            if (IsArc(off, vy, wz)) {
              ++arcs;
              EXPECT_EQ(std::signbit(on.steering), std::signbit(off.steering));
              EXPECT_GT(std::abs(on.steering), std::abs(off.steering));
            } else {
              ASSERT_TRUE(SameBits(on.steering, off.steering));
              ASSERT_EQ(on.steering_clamped, off.steering_clamped);
            }
          }
        }
      }
    }
  }
  EXPECT_GT(arcs, 100);
}

// The value sent for an arc of radius R is the inner wheels' angle, by two independent forms,
// through the same bound and clamp as today, signed by wz * vx as today.
TEST(ArcSteering, InnerAngleByTwoIndependentForms)
{
  for (const auto & entry : AllLimits()) {
    const ml::Limits & limits = entry.second;
    for (double r = limits.min_turn_radius; r < 100.0; r *= 1.003) {
      for (double v : {-1.5, -0.5, -0.05, 0.05, 0.5, 1.5}) {
        for (double turn : {-1.0, 1.0}) {
          const double vx = v;
          const double wz = turn * std::abs(v) / r;
          const double radius = std::abs(vx) / std::abs(wz);   // as the function computes it
          if (radius < limits.min_turn_radius) {
            continue;   // rounding put it below the spin threshold
          }
          SCOPED_TRACE(::testing::Message() << entry.first << " R " << radius << " vx " << vx);
          const ml::MotionCommand off =
            ml::CommandFromTwist(vx, 0.0, wz, limits, kDefaultZero, false);
          const ml::MotionCommand on =
            ml::CommandFromTwist(vx, 0.0, wz, limits, kDefaultZero, true);
          ASSERT_EQ(on.mode, ml::kModeAckermann);
          // Today's value is never clamped for these models, so it is the central angle itself.
          ASSERT_FALSE(off.steering_clamped);
          bool clamped_a = false;
          bool clamped_b = false;
          const double a = BoundAndClamp(InnerFromRadius(radius, limits), limits, &clamped_a);
          const double b = BoundAndClamp(
            std::abs(VendorCentralToInner(off.steering, limits)), limits, &clamped_b);
          const double sign = (wz * vx) >= 0.0 ? 1.0 : -1.0;
          EXPECT_NEAR(on.steering, sign * a, 1e-12);
          EXPECT_NEAR(on.steering, sign * b, 1e-12);
          EXPECT_EQ(on.steering_clamped, clamped_a);
          EXPECT_EQ(on.steering_clamped, clamped_b);
        }
      }
    }
  }
}

// No limit is widened: the value never exceeds today's bound or clamp, the clamp is flagged
// exactly when it acts, and the radius below which the driver spins is the same on and off.
TEST(ArcSteering, LimitsAreNotWidenedNearTheClamp)
{
  for (const auto & entry : AllLimits()) {
    const ml::Limits & limits = entry.second;
    // spin threshold: just below it both spin, at it both drive an arc
    for (bool inner : {false, true}) {
      const double v = 0.5;
      const ml::MotionCommand below = ml::CommandFromTwist(
        v, 0.0, v / (limits.min_turn_radius * 0.999), limits, kDefaultZero, inner);
      const ml::MotionCommand at = ml::CommandFromTwist(
        limits.min_turn_radius, 0.0, 1.0, limits, kDefaultZero, inner);
      EXPECT_EQ(below.mode, ml::kModeSpin) << entry.first;
      EXPECT_EQ(at.mode, ml::kModeAckermann) << entry.first;
    }
    for (double r = limits.min_turn_radius; r < 5.0; r += 0.0005) {
      const double wz = 1.0 / r;
      const double radius = 1.0 / std::abs(wz);
      if (radius < limits.min_turn_radius) {
        continue;
      }
      const ml::MotionCommand on = ml::CommandFromTwist(1.0, 0.0, wz, limits, kDefaultZero, true);
      ASSERT_EQ(on.mode, ml::kModeAckermann);
      EXPECT_LE(std::abs(on.steering), limits.max_steer_angle_ackermann);
      EXPECT_LE(std::abs(on.steering), ml::kMaxArcInnerAngle);
      const double unclamped = std::min(InnerFromRadius(radius, limits), ml::kMaxArcInnerAngle);
      EXPECT_EQ(on.steering_clamped, unclamped > limits.max_steer_angle_ackermann)
        << entry.first << " R " << radius;
    }
  }
}

// The numbers for the Ranger Mini 3.0: a 1 m arc, the four sign cases and the clamp edge.
TEST(ArcSteering, Mini3Numbers)
{
  // 1 m arc: today 0.24215 (242 in the frame), inner 0.29325 (293).
  const ml::MotionCommand off = ml::CommandFromTwist(0.05, 0.0, 0.05, kV3, kDefaultZero, false);
  const ml::MotionCommand on = ml::CommandFromTwist(0.05, 0.0, 0.05, kV3, kDefaultZero, true);
  EXPECT_NEAR(off.steering, 0.24215, 1e-5);
  EXPECT_NEAR(on.steering, 0.29325, 1e-5);
  EXPECT_EQ(Encode(off.steering), 242);
  EXPECT_EQ(Encode(on.steering), 293);
  // Signs as today for the four 1 m arcs (forward and backward, either turn).
  EXPECT_LT(ml::CommandFromTwist(0.05, 0.0, -0.05, kV3, kDefaultZero, true).steering, 0.0);
  EXPECT_LT(ml::CommandFromTwist(-0.05, 0.0, 0.05, kV3, kDefaultZero, true).steering, 0.0);
  EXPECT_GT(ml::CommandFromTwist(-0.05, 0.0, -0.05, kV3, kDefaultZero, true).steering, 0.0);
  // The clamp acts below R = (L / 2) / tan(0.601) + T / 2 = 0.5423 m, down to the spin
  // threshold 0.4764 m; today it never acts on this base.
  const double r_clamp = (kV3.wheelbase / 2.0) / std::tan(kV3.max_steer_angle_ackermann) +
    kV3.track / 2.0;
  EXPECT_NEAR(r_clamp, 0.5423, 1e-4);
  EXPECT_FALSE(ml::CommandFromTwist(r_clamp * 1.0001, 0.0, 1.0, kV3, kDefaultZero, true)
    .steering_clamped);
  EXPECT_TRUE(ml::CommandFromTwist(r_clamp * 0.9999, 0.0, 1.0, kV3, kDefaultZero, true)
    .steering_clamped);
  const ml::MotionCommand tightest =
    ml::CommandFromTwist(kV3.min_turn_radius, 0.0, 1.0, kV3, kDefaultZero, true);
  EXPECT_TRUE(tightest.steering_clamped);
  EXPECT_EQ(tightest.steering, kV3.max_steer_angle_ackermann);
}

// The command path holds no state: the same twist gives the same command whatever came before,
// with the parameter on or off.
TEST(ArcSteering, NoResultDependsOnEarlierCommands)
{
  const std::vector<std::tuple<double, double, double>> twists = {
    {0.05, 0.0, 0.05}, {-0.05, 0.0, 0.05}, {0.05, 0.0, -0.05}, {-0.05, 0.0, -0.05},
    {0.5, 0.0, 1.0}, {0.05, 0.05, 0.0}, {0.0, 0.0, 0.2}, {0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}};
  for (bool inner : {false, true}) {
    std::vector<ml::MotionCommand> first;
    for (const auto & t : twists) {
      first.push_back(ml::CommandFromTwist(
          std::get<0>(t), std::get<1>(t), std::get<2>(t), kV3, kDefaultZero, inner));
    }
    for (size_t i = twists.size(); i-- > 0; ) {
      // different earlier commands, with the other setting in between
      ml::CommandFromTwist(0.3, 0.0, -0.4, kV3, kDefaultZero, !inner);
      ml::CommandFromTwist(0.0, -0.05, 0.0, kV3, kDefaultZero, inner);
      const auto & t = twists[i];
      const ml::MotionCommand c = ml::CommandFromTwist(
        std::get<0>(t), std::get<1>(t), std::get<2>(t), kV3, kDefaultZero, inner);
      EXPECT_EQ(c.mode, first[i].mode);
      EXPECT_TRUE(SameBits(c.speed, first[i].speed));
      EXPECT_TRUE(SameBits(c.steering, first[i].steering));
      EXPECT_TRUE(SameBits(c.angular, first[i].angular));
      EXPECT_EQ(c.steering_clamped, first[i].steering_clamped);
    }
  }
}

// The angle and its inverse: the first form above, and the radius back from either angle.
TEST(ArcRadiusLimit, AngleAndRadiusAreInverse)
{
  for (const auto & entry : AllLimits()) {
    const ml::Limits & limits = entry.second;
    for (double r = limits.min_turn_radius; r < 50.0; r *= 1.01) {
      EXPECT_NEAR(ml::ArcSteeringAngle(r, limits, true), InnerFromRadius(r, limits), 1e-15);
      EXPECT_NEAR(
        ml::ArcSteeringAngle(r, limits, false), std::atan((limits.wheelbase / 2.0) / r), 1e-15);
      for (bool inner : {false, true}) {
        const double a = ml::ArcSteeringAngle(r, limits, inner);
        EXPECT_NEAR(ml::ArcRadiusOfSteering(a, limits, inner), r, r * 1e-12) << entry.first;
        EXPECT_NEAR(ml::ArcRadiusOfSteering(-a, limits, inner), r, r * 1e-12) << entry.first;
      }
    }
  }
}

// The condition of the clamp warning: an arc is reported exactly when the bound or the clamp
// made its steering smaller than the angle for the commanded radius, with both radii. Reading
// the command leaves it as it was.
TEST(ArcRadiusLimit, ReportedExactlyWhenTheSteeringIsReduced)
{
  ml::Limits wide = kV3;                     // a clamp above the 40 degree bound: the bound acts
  wide.max_steer_angle_ackermann = 1.0;
  wide.min_turn_radius = 0.2;
  std::map<std::string, ml::Limits> all = AllLimits();
  all.emplace("wide", wide);
  for (const auto & entry : all) {
    const ml::Limits & limits = entry.second;
    for (bool inner : {false, true}) {
      for (double r = limits.min_turn_radius; r < 5.0; r += 0.0005) {
        for (double vx : {-0.5, 0.5}) {
          for (double turn : {-1.0, 1.0}) {
            const double wz = turn * std::abs(vx) / r;
            const ml::MotionCommand c =
              ml::CommandFromTwist(vx, 0.0, wz, limits, kDefaultZero, inner);
            if (c.mode != ml::kModeAckermann) {
              continue;                      // rounding put |vx| / |wz| under the spin threshold
            }
            const ml::MotionCommand before = c;
            const ml::ArcRadiusLimit a = ml::CheckArcRadiusLimit(vx, wz, c, limits, inner);
            const double radius = std::abs(vx) / std::abs(wz);
            const double wanted = ml::ArcSteeringAngle(radius, limits, inner);
            const double allowed =
              std::min(ml::kMaxArcInnerAngle, limits.max_steer_angle_ackermann);
            SCOPED_TRACE(::testing::Message() << entry.first << " inner " << inner << " R " <<
              radius);
            EXPECT_EQ(a.limited, wanted > allowed);
            if (a.limited) {
              EXPECT_EQ(a.commanded, radius);
              EXPECT_NEAR(a.delivered, ml::ArcRadiusOfSteering(allowed, limits, inner), 1e-12);
              EXPECT_GT(a.delivered, a.commanded);
            }
            EXPECT_EQ(c.mode, before.mode);
            EXPECT_TRUE(SameBits(c.speed, before.speed));
            EXPECT_TRUE(SameBits(c.steering, before.steering));
            EXPECT_TRUE(SameBits(c.angular, before.angular));
            EXPECT_EQ(c.steering_clamped, before.steering_clamped);
          }
        }
      }
    }
  }
}

// The Ranger Mini 3.0: with the inner angle, commanded radii from the spin threshold to 0.542 m
// are reported and driven at about 0.542 m; with the central angle nothing is reported.
TEST(ArcRadiusLimit, Mini3Numbers)
{
  const ml::MotionCommand half = ml::CommandFromTwist(0.05, 0.0, 0.1, kV3, kDefaultZero, true);
  const ml::ArcRadiusLimit a = ml::CheckArcRadiusLimit(0.05, 0.1, half, kV3, true);
  EXPECT_TRUE(a.limited);
  EXPECT_DOUBLE_EQ(a.commanded, 0.5);
  EXPECT_NEAR(a.delivered, 0.5423, 1e-4);
  for (double r : {0.55, 1.0, 10.0}) {
    const ml::MotionCommand c = ml::CommandFromTwist(0.05, 0.0, 0.05 / r, kV3, kDefaultZero, true);
    EXPECT_FALSE(ml::CheckArcRadiusLimit(0.05, 0.05 / r, c, kV3, true).limited) << r;
  }
  for (double r = kV3.min_turn_radius; r < 5.0; r += 0.0005) {
    const ml::MotionCommand c = ml::CommandFromTwist(0.5, 0.0, 0.5 / r, kV3, kDefaultZero, false);
    EXPECT_FALSE(ml::CheckArcRadiusLimit(0.5, 0.5 / r, c, kV3, false).limited) << r;
  }
}

// Nothing but an arc is ever reported: straight, a dropped tiny turn, spin, oblique, sideways,
// zero (every policy) and a twist that is not finite.
TEST(ArcRadiusLimit, OnlyArcsAreReported)
{
  const double nan = std::nan("");
  const std::vector<std::tuple<double, double, double>> twists = {
    {0.05, 0.0, 0.0}, {0.05, 0.0, 1e-7}, {0.0, 0.0, 0.2}, {0.05, 0.0, 0.2}, {0.05, 0.05, 0.0},
    {0.05, 0.05, 0.3}, {0.0, -0.05, 0.0}, {0.0, 0.0, 0.0}, {nan, 0.0, 0.1}, {0.05, 0.0, nan}};
  for (const auto & entry : AllLimits()) {
    for (bool inner : {false, true}) {
      for (const ml::ZeroCommandPolicy & policy : Policies()) {
        for (const auto & t : twists) {
          const double vx = std::get<0>(t);
          const double wz = std::get<2>(t);
          const ml::MotionCommand c =
            ml::CommandFromTwist(vx, std::get<1>(t), wz, entry.second, policy, inner);
          EXPECT_FALSE(ml::CheckArcRadiusLimit(vx, wz, c, entry.second, inner).limited)
            << entry.first << " (" << vx << ", " << std::get<1>(t) << ", " << wz << ")";
        }
      }
    }
  }
}
