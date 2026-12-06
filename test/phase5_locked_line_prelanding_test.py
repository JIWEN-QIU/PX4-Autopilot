#!/usr/bin/env python3
"""Compile and execute real Phase5 prelanding line arbitration and guidance on the host.

This checks the LAND prelanding window, immutable consumer ownership, and heading-only
PX4 guidance policy. It is a pure C++ host harness, not SITL or flight acceptance evidence.
"""
from pathlib import Path
import subprocess
import tempfile

PX4_ROOT = Path(__file__).resolve().parents[1]
RUNWAY_DIR = PX4_ROOT / "src/modules/fw_mode_manager/runway_takeoff"

CPP = r'''#include "Phase5Rollout.h"
#include "Phase5RolloutLine.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace runwaytakeoff;
using Arbiter = Phase5Rollout;
static int checks=0, failures=0;
static void check(bool ok, const char *name) {
  ++checks;
  std::printf("CHECK %s %s\n", name, ok ? "PASS" : "FAIL");
  if (!ok) ++failures;
}
static Arbiter::Inputs preland(uint64_t now) {
  Arbiter::Inputs i{};
  i.enabled=true; i.armed=true; i.auto_enabled=true; i.landed=false;
  i.prelanding_neutral=true; i.line_tracking_enabled=true; i.line_prelanding_window=true;
  i.line_guidance_valid=true; i.line_heading_rad_ned=0.45f;
  i.session_valid=true; i.session_matches=true; i.session_key=71;
  i.speed_valid=true; i.ground_speed_m_s=0.0f; i.speed_sample_us=now;
  i.publisher=Arbiter::PUBLISHER_LANDING;
  return i;
}
static void grantRegistry(Phase5WheelConsumerRegistry &r, uint64_t now) {
  r.settleProcessIdentity(0x5048415345ULL);
  r.beginConsumer(now);
  r.consumerInitialised(now);
}
static bool lineOwner(const Arbiter::Verdict &v, float heading) {
  return v.authoritative && v.owner==Arbiter::OWNER_PX4_LINE
    && v.reason==Arbiter::REASON_LINE_ACTIVE && v.wheel_enabled && !v.wheel_neutral
    && std::fabs(v.wheel_heading_rad-heading)<1e-6f && !v.vision_authority
    && v.frame_purpose==PURPOSE_PHASE5_LINE;
}
static bool notLineOwner(const Arbiter::Verdict &v) {
  return v.owner!=Arbiter::OWNER_PX4_LINE && v.frame_purpose!=PURPOSE_PHASE5_LINE
    && !v.vision_authority;
}
static bool cleanup(const Arbiter::Verdict &v, uint64_t token) {
  return v.authoritative && v.owner==Arbiter::OWNER_NEUTRAL_RESET
    && v.wheel_enabled && v.wheel_neutral && std::isnan(v.wheel_heading_rad)
    && v.neutral_reset_issued && v.reset_pending && !v.vision_authority
    && v.frame_purpose==PURPOSE_PHASE5_CLEANUP && v.ownership_token==token;
}
int main() {
  constexpr uint64_t t=1'000'000;
  constexpr float locked=0.45f;

  // A final LAND cycle may allocate one PX4 line owner before landed. The registry grant and
  // consumer receipt are real, and both preland and the landed transition keep that same token.
  Phase5WheelConsumerRegistry registry{}; grantRegistry(registry,t);
  Arbiter::State state{}; auto i=preland(t); i.phase5_registry=&registry;
  i.evidence_received=true; i.evidence_fresh=true; i.evidence_valid=true;
  i.evidence_session_matches=true; i.evidence_heading_rad_ned=-1.0f;
  auto active=Arbiter::evaluate(i,t,state);
  const uint64_t token=active.ownership_token;
  check(lineOwner(active,locked) && token>0 && active.ownership_allocated,
        "final_land_prelanding_allocates_px4_line_owner_without_visual_authority");
  check(registry.binding().owner==Arbiter::OWNER_PX4_LINE
        && registry.binding().owner_token==token
        && registry.obligation()==OBLIGATION_POSSIBLY_OWNED,
        "registry_records_px4_line_owner_and_immutable_token");
  check(registry.consumeVision(token,t+1)==REGISTRY_OK
        && registry.obligation()==OBLIGATION_ACTIVE,
        "registered_consumer_can_consume_prelanding_line_grant");
  auto reaffirmed=Arbiter::evaluate(i,t+20'000,state);
  check(lineOwner(reaffirmed,locked) && reaffirmed.ownership_token==token
        && !reaffirmed.ownership_allocated,
        "prelanding_line_reaffirms_same_consumer_token");
  i.landed=true; i.speed_sample_us=t+40'000;
  auto touchdown=Arbiter::evaluate(i,t+40'000,state);
  check(lineOwner(touchdown,locked) && touchdown.ownership_token==token
        && !touchdown.ownership_allocated && registry.binding().owner_token==token,
        "touchdown_continues_prelanding_line_with_same_token");

  // The low-speed sample may be repeatedly valid for longer than the full stop dwell. Before
  // PX4 says landed, no disarm approval or landed-only dwell credit may accrue.
  Phase5WheelConsumerRegistry dwell_registry{}; grantRegistry(dwell_registry,t);
  Arbiter::State dwell_state{}; auto dwell_i=preland(t); dwell_i.phase5_registry=&dwell_registry;
  auto d0=Arbiter::evaluate(dwell_i,t,dwell_state);
  dwell_i.speed_sample_us=t+3'100'000;
  auto d1=Arbiter::evaluate(dwell_i,t+3'100'000,dwell_state);
  check(lineOwner(d0,locked) && lineOwner(d1,locked)
        && !d0.disarm_ready && !d1.disarm_ready && !d0.defer_disarm && !d1.defer_disarm
        && d0.stop_dwell_elapsed_us==0 && d1.stop_dwell_elapsed_us==0,
        "prelanding_never_accumulates_landed_stop_dwell_or_approves_disarm");

  // Every additional gate is required for early line ownership.
  auto rejected=[&](Arbiter::Inputs bad, const char *name) {
    Arbiter::State s{}; s.session_key=71;
    auto v=Arbiter::evaluate(bad,t,s);
    check(notLineOwner(v),name);
  };
  auto no_window=preland(t); no_window.line_prelanding_window=false;
  rejected(no_window,"unchecked_prelanding_window_rejects_early_line_owner");
  auto takeoff=preland(t); takeoff.publisher=Arbiter::PUBLISHER_TAKEOFF;
  takeoff.prelanding_neutral=false;
  rejected(takeoff,"takeoff_publisher_rejects_early_line_owner");
  auto no_publisher=preland(t); no_publisher.publisher=Arbiter::PUBLISHER_NONE;
  no_publisher.prelanding_neutral=false;
  rejected(no_publisher,"rollout_publisher_none_rejects_airborne_line_owner");
  auto manual=preland(t); manual.manual_override=true;
  rejected(manual,"manual_override_rejects_early_line_owner");
  auto bad_session=preland(t); bad_session.session_valid=false;
  rejected(bad_session,"invalid_session_rejects_early_line_owner");
  auto mismatch=preland(t); mismatch.session_matches=false;
  rejected(mismatch,"mismatched_session_rejects_early_line_owner");
  auto disabled=preland(t); disabled.enabled=false;
  rejected(disabled,"disabled_feature_rejects_early_line_owner");

  // If the selected line source fails, valid visual evidence cannot take its place. The release
  // carries the exact token that the line consumer already consumed and leaves it owed in registry.
  Phase5WheelConsumerRegistry cleanup_registry{}; grantRegistry(cleanup_registry,t);
  Arbiter::State cleanup_state{}; auto cleanup_i=preland(t); cleanup_i.phase5_registry=&cleanup_registry;
  auto line_active=Arbiter::evaluate(cleanup_i,t,cleanup_state);
  const uint64_t cleanup_token=line_active.ownership_token;
  cleanup_registry.consumeVision(cleanup_token,t+1);
  cleanup_i.evidence_received=true; cleanup_i.evidence_fresh=true; cleanup_i.evidence_valid=true;
  cleanup_i.evidence_session_matches=true; cleanup_i.evidence_heading_rad_ned=-1.0f;
  auto line_again=Arbiter::evaluate(cleanup_i,t+20'000,cleanup_state);
  cleanup_i.line_guidance_valid=false; cleanup_i.line_heading_rad_ned=NAN;
  auto source_failed=Arbiter::evaluate(cleanup_i,t+40'000,cleanup_state);
  check(lineOwner(line_again,locked) && line_again.ownership_token==cleanup_token,
        "source_failure_case_starts_with_reaffirmed_line_token");
  check(cleanup(source_failed,cleanup_token) && source_failed.reason==Arbiter::REASON_LINE_UNAVAILABLE,
        "invalid_line_source_uses_neutral_cleanup_with_same_token");
  check(!source_failed.vision_authority && cleanup_registry.ownerToken()==cleanup_token
        && cleanup_registry.obligation()==OBLIGATION_OWED,
        "invalid_line_source_cannot_transfer_authority_or_lose_token");

  // Heading-only mode still passes the ordinary input/freshness gates and computes cross-track
  // diagnostics, but its output remains the locked heading despite a large lateral offset.
  Phase5RolloutLine::Inputs line{};
  line.eligible=true; line.position_valid=true; line.velocity_valid=true; line.heading_valid=true;
  line.heading_only=true; line.position_timestamp=t; line.heading_timestamp=t;
  line.x=12.0f; line.y=7.0f; line.vx=0.0f; line.vy=4.0f;
  line.origin_x=0.0f; line.origin_y=0.0f; line.locked_heading=locked;
  auto heading_only=Phase5RolloutLine::evaluate(line,t+1);
  check(heading_only.valid && heading_only.reason==Phase5RolloutLine::TRACKING
        && std::fabs(heading_only.cross_track)>1.0f
        && std::fabs(heading_only.heading-locked)<1e-6f,
        "heading_only_prelanding_ignores_lateral_offset_but_reports_cross_track");
  line.heading_only=false;
  auto landed_guidance=Phase5RolloutLine::evaluate(line,t+1);
  check(landed_guidance.valid && std::fabs(landed_guidance.cross_track)>1.0f
        && std::fabs(landed_guidance.heading-locked)>1e-3f,
        "landed_guidance_applies_normal_lateral_correction");
  line.heading_only=true; line.position_timestamp=t-250'001;
  auto stale=Phase5RolloutLine::evaluate(line,t+1);
  check(!stale.valid && stale.reason==Phase5RolloutLine::STALE,
        "heading_only_does_not_bypass_stale_sample_rejection");

  std::printf("SUMMARY checks=%d failures=%d\n",checks,failures);
  return failures==0 ? 0 : 1;
}
'''

with tempfile.TemporaryDirectory(prefix="phase5-locked-line-prelanding-") as td:
    source = Path(td) / "phase5_locked_line_prelanding_test.cpp"
    binary = Path(td) / "phase5_locked_line_prelanding_test"
    source.write_text(CPP)
    subprocess.run([
        "g++", "-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror",
        "-I", str(RUNWAY_DIR), "-o", str(binary), str(source),
        str(RUNWAY_DIR / "Phase5Rollout.cpp"),
    ], check=True)
    subprocess.run([str(binary)], check=True)
