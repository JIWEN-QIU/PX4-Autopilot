#!/usr/bin/env python3
"""Compile and run a standalone C++ contract test for Phase5RolloutLine.

This is a deterministic kinematic gate for the pure header. It is not SITL or
flight acceptance evidence.
"""
from pathlib import Path
import subprocess
import tempfile

PX4_ROOT = Path(__file__).resolve().parents[1]
HEADER_DIR = PX4_ROOT / "src/modules/fw_mode_manager/runway_takeoff"

CPP = r'''#include "Phase5RolloutLine.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

using runwaytakeoff::Phase5RolloutLine;
static int checks = 0;
static void require(bool ok, const std::string &what) {
  ++checks;
  if (!ok) { std::cerr << "FAIL: " << what << "\n"; std::exit(1); }
}
static bool near(float a, float b, float eps=1e-4f) { return std::fabs(a-b) <= eps; }
static float wrap(float a) { return std::atan2(std::sin(a), std::cos(a)); }
static Phase5RolloutLine::Inputs valid() {
  Phase5RolloutLine::Inputs i{};
  i.eligible=true; i.position_valid=true; i.velocity_valid=true; i.heading_valid=true;
  i.position_timestamp=900000; i.heading_timestamp=900000;
  i.x=0; i.y=0; i.vx=2; i.vy=0; i.origin_x=0; i.origin_y=0; i.locked_heading=0;
  return i;
}

int main() {
  constexpr uint64_t now=1000000;
  auto i=valid();

  // A fixed offset origin defines the tracked line; guidance must not return to y=0.
  i.origin_y=5; i.y=5;
  auto on_offset=Phase5RolloutLine::evaluate(i, now);
  require(on_offset.valid && near(on_offset.cross_track,0), "offset line is the zero-error track");
  i.y=0;
  auto centerline=Phase5RolloutLine::evaluate(i, now);
  require(centerline.valid && centerline.cross_track < -4.99f, "runway centerline is offset from the locked line");
  require(centerline.heading > 0.0f, "guidance from the centerline points back toward the offset line");

  // Rotation changes the cross-track axis and preserves the locked course.
  i=valid(); i.locked_heading=static_cast<float>(M_PI/2); i.x=-2; i.y=0; i.vx=0; i.vy=2;
  auto rotated=Phase5RolloutLine::evaluate(i, now);
  require(rotated.valid && near(rotated.cross_track,2), "rotated line cross-track projection");
  require(near(rotated.cross_speed,0), "velocity along rotated runway has no cross-speed");

  i=valid(); i.y=2;
  auto left_error=Phase5RolloutLine::evaluate(i, now);
  i.y=-2;
  auto right_error=Phase5RolloutLine::evaluate(i, now);
  require(left_error.valid && right_error.valid && left_error.heading<0 && right_error.heading>0,
          "opposite lateral errors produce opposite correction signs");
  i=valid(); i.y=2; i.vy=1;
  auto moving_away=Phase5RolloutLine::evaluate(i, now);
  i.vy=-1;
  auto moving_toward=Phase5RolloutLine::evaluate(i, now);
  require(moving_away.valid && moving_toward.valid && moving_away.heading<moving_toward.heading,
          "cross-track velocity damps or increases correction according to motion");

  i=valid(); i.y=100;
  auto saturated=Phase5RolloutLine::evaluate(i, now);
  require(saturated.valid && near(std::fabs(saturated.heading), i.max_correction_rad, 2e-4f),
          "large error saturates correction at configured limit");

  i=valid(); i.vx=0.3f; i.vy=0;
  auto stopped=Phase5RolloutLine::evaluate(i, now);
  require(stopped.stopped && !stopped.valid && stopped.reason==Phase5RolloutLine::STOPPED,
          "low speed returns stopped verdict");

  i=valid(); i.eligible=false;
  auto unauthorized=Phase5RolloutLine::evaluate(i, now);
  require(!unauthorized.valid && unauthorized.reason==Phase5RolloutLine::NOT_READY, "unauthorized request rejected");
  for (int field=0; field<3; ++field) {
    i=valid();
    if (field==0) i.position_valid=false;
    if (field==1) i.velocity_valid=false;
    if (field==2) i.heading_valid=false;
    auto v=Phase5RolloutLine::evaluate(i, now);
    require(!v.valid && v.reason==Phase5RolloutLine::INVALID, "missing position, velocity, or heading rejected");
  }
  for (int field=0; field<9; ++field) {
    i=valid(); const float nan=std::numeric_limits<float>::quiet_NaN();
    switch(field) {
      case 0: i.x=nan; break; case 1: i.y=nan; break; case 2: i.vx=nan; break;
      case 3: i.vy=nan; break; case 4: i.origin_x=nan; break; case 5: i.origin_y=nan; break;
      case 6: i.locked_heading=nan; break; case 7: i.lookahead_time=nan; break; case 8: i.max_correction_rad=nan; break;
    }
    auto v=Phase5RolloutLine::evaluate(i, now);
    require(!v.valid && v.reason==Phase5RolloutLine::INVALID, "NaN input rejected");
  }
  i=valid(); i.position_timestamp=now-250001;
  require(Phase5RolloutLine::evaluate(i,now).reason==Phase5RolloutLine::STALE, "stale position rejected");
  i=valid(); i.heading_timestamp=now-250001;
  require(Phase5RolloutLine::evaluate(i,now).reason==Phase5RolloutLine::STALE, "stale heading rejected");
  i=valid(); i.position_timestamp=0;
  require(Phase5RolloutLine::evaluate(i,now).reason==Phase5RolloutLine::STALE, "zero timestamp rejected");
  i=valid(); i.position_timestamp=now+1;
  require(Phase5RolloutLine::evaluate(i,now).reason==Phase5RolloutLine::STALE, "future position rejected");
  i=valid(); i.heading_timestamp=now+1;
  require(Phase5RolloutLine::evaluate(i,now).reason==Phase5RolloutLine::STALE, "future heading rejected");

  for (int sign : {-1,1}) {
    i=valid(); i.locked_heading=sign*static_cast<float>(M_PI)-0.01f; i.y=0.5f;
    auto edge=Phase5RolloutLine::evaluate(i,now);
    require(edge.valid && std::isfinite(edge.heading) && std::fabs(wrap(edge.heading-i.locked_heading))<0.2f,
            "heading correction remains continuous at +/-pi boundary");
  }

  // Generic fixed-step point-mass replay in runway coordinates, for several
  // offsets and runway rotations. This exercises convergence, bounded excursion,
  // and timestamped inputs without fitting a single flight trace.
  for (float theta : {0.0f, 0.7f, -1.2f}) for (float initial_y : {-5.0f,-2.0f,2.0f,5.0f}) {
    float along=0, cross=initial_y, heading=theta, max_abs_cross=std::fabs(cross);
    constexpr float speed=3.0f, dt=0.05f;
    for (int step=0; step<240; ++step) {
      const float c=std::cos(theta), s=std::sin(theta);
      auto sim=valid(); sim.locked_heading=theta;
      sim.x=100.0f+along*c-cross*s; sim.y=-30.0f+along*s+cross*c;
      sim.origin_x=100.0f; sim.origin_y=-30.0f;
      sim.vx=speed*std::cos(heading); sim.vy=speed*std::sin(heading);
      sim.position_timestamp=now; sim.heading_timestamp=now;
      auto cmd=Phase5RolloutLine::evaluate(sim,now);
      require(cmd.valid && std::fabs(wrap(cmd.heading-theta))<=sim.max_correction_rad+1e-4f,
              "replay emits bounded valid guidance");
      heading=cmd.heading;
      along += speed*std::cos(wrap(heading-theta))*dt;
      cross += speed*std::sin(wrap(heading-theta))*dt;
      max_abs_cross=std::fmax(max_abs_cross,std::fabs(cross));
    }
    require(std::fabs(cross)<std::fabs(initial_y)*0.25f, "replay lateral error converges across generic initial offsets");
    require(max_abs_cross<=std::fabs(initial_y)+0.25f, "replay lateral excursion remains bounded");
  }
  std::cout << "PASS: " << checks << " assertions; pure C++ deterministic kinematic gate only (not SITL acceptance).\n";
}
'''

with tempfile.TemporaryDirectory(prefix="phase5-line-") as td:
    source = Path(td) / "phase5_locked_line_test.cpp"
    binary = Path(td) / "phase5_locked_line_test"
    source.write_text(CPP)
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(HEADER_DIR), str(source), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
