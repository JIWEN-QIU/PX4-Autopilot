#!/usr/bin/env python3
"""Compile and execute real Phase5Rollout line-mode arbitration on the host.

This exercises the production arbiter and registry. It is a pure C++ policy
harness, not SITL or flight acceptance evidence.
"""
from pathlib import Path
import subprocess
import tempfile

PX4_ROOT = Path(__file__).resolve().parents[1]
RUNWAY_DIR = PX4_ROOT / "src/modules/fw_mode_manager/runway_takeoff"

CPP = r'''#include "Phase5Rollout.h"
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
static Arbiter::Inputs live(uint64_t now) {
  Arbiter::Inputs i{};
  i.enabled=true; i.armed=true; i.auto_enabled=true; i.landed=true;
  i.session_valid=true; i.session_matches=true; i.session_key=71;
  i.speed_valid=true; i.ground_speed_m_s=0.0f; i.speed_sample_us=now;
  i.wheel_consumer_heartbeat_us=0;
  i.publisher=Arbiter::PUBLISHER_NONE;
  return i;
}
static void lineOn(Arbiter::Inputs &i, float heading=0.45f) {
  i.line_tracking_enabled=true; i.line_guidance_valid=true;
  i.line_stopped=false; i.line_heading_rad_ned=heading;
}
static bool lineOwner(const Arbiter::Verdict &v, float expected) {
  return v.authoritative && v.owner==Arbiter::OWNER_PX4_LINE
    && v.reason==Arbiter::REASON_LINE_ACTIVE && v.wheel_enabled && !v.wheel_neutral
    && std::fabs(v.wheel_heading_rad-expected)<1e-6f && !v.vision_authority;
}
static void grantRegistry(Phase5WheelConsumerRegistry &r, uint64_t now) {
  r.settleProcessIdentity(0x5048415345ULL);
  r.beginConsumer(now);
  r.consumerInitialised(now);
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

  // Actual registry grant and consumer token: visual evidence remains entirely default-invalid.
  Phase5WheelConsumerRegistry registry{}; grantRegistry(registry,t);
  Arbiter::State state{}; state.session_key=71; auto i=live(t); lineOn(i,locked); i.phase5_registry=&registry;
  auto active=Arbiter::evaluate(i,t,state);
  const uint64_t token=active.ownership_token;
  check(lineOwner(active,locked), "line_guidance_owns_with_all_visual_fields_invalid");
  check(active.frame_purpose==PURPOSE_PHASE5_LINE && token>0 && active.ownership_allocated,
        "line_frame_purpose_and_new_token_are_stamped");
  check(registry.processId()==0x5048415345ULL && registry.registration()==CONSUMER_GRANTABLE
        && registry.binding().owner==4 && registry.binding().owner_token==token,
        "real_registry_grants_owner_four_and_records_token");
  check(registry.consumeVision(token,t+1)==REGISTRY_OK && registry.obligation()==OBLIGATION_ACTIVE,
        "registered_consumer_can_consume_line_grant");

  // Production evaluates the same session before touchdown. Starting from a default State, let
  // that pre-landed path settle its session/source markers before granting a landed line owner.
  Phase5WheelConsumerRegistry startup_registry{}; grantRegistry(startup_registry,t);
  Arbiter::State startup_state{}; auto startup_i=live(t); lineOn(startup_i,locked);
  startup_i.phase5_registry=&startup_registry; startup_i.landed=false;
  auto prelanded_first=Arbiter::evaluate(startup_i,t,startup_state);
  auto prelanded_second=Arbiter::evaluate(startup_i,t+20'000,startup_state);
  startup_i.landed=true; startup_i.speed_sample_us=t+40'000;
  auto touchdown=Arbiter::evaluate(startup_i,t+40'000,startup_state);
  check(!prelanded_first.authoritative && !prelanded_second.authoritative
        && lineOwner(touchdown,locked) && touchdown.frame_purpose==PURPOSE_PHASE5_LINE
        && startup_registry.binding().owner==4,
        "default_state_prelanded_session_enters_touchdown_line_arbitration");

  // A session may first reach this arbiter after touchdown. Its initial session-key assignment
  // must also initialize the selected source so the next line cycle reaffirms, rather than releases,
  // the ownership just consumed by the wheel consumer.
  Phase5WheelConsumerRegistry direct_start_registry{}; grantRegistry(direct_start_registry,t);
  Arbiter::State direct_start_state{}; auto direct_start_i=live(t); lineOn(direct_start_i,locked);
  direct_start_i.phase5_registry=&direct_start_registry;
  auto direct_start=Arbiter::evaluate(direct_start_i,t,direct_start_state);
  const uint64_t direct_start_token=direct_start.ownership_token;
  const uint8_t direct_consume=direct_start_registry.consumeVision(direct_start_token,t+1);
  auto direct_next=Arbiter::evaluate(direct_start_i,t+20'000,direct_start_state);
  check(lineOwner(direct_start,locked) && direct_start_token>0
        && direct_consume==REGISTRY_OK,
        "default_state_landed_first_frame_grants_and_consumer_takes_line_token");
  check(lineOwner(direct_next,locked) && direct_next.ownership_token==direct_start_token
        && !direct_next.ownership_allocated && direct_start_registry.obligation()==OBLIGATION_ACTIVE,
        "default_state_landed_second_frame_reaffirms_line_without_neutral_cleanup");

  // A valid visual request cannot take over when the selected line source fails.
  auto active_again=Arbiter::evaluate(i,t+20'000,state);
  check(lineOwner(active_again,locked) && active_again.ownership_token==token
        && !active_again.ownership_allocated,
        "line_owner_reaffirms_same_registry_token_on_next_cycle");
  i.evidence_received=true; i.evidence_fresh=true; i.evidence_valid=true;
  i.evidence_session_matches=true; i.evidence_heading_rad_ned=-1.0f;
  i.line_guidance_valid=false; i.line_heading_rad_ned=NAN;
  auto invalid_source=Arbiter::evaluate(i,t+40'000,state);
  check(cleanup(invalid_source,token) && invalid_source.reason==Arbiter::REASON_LINE_UNAVAILABLE,
        "invalid_line_source_releases_through_neutral_cleanup");
  check(!invalid_source.vision_authority && registry.obligation()==OBLIGATION_OWED
        && registry.ownerToken()==token,
        "valid_visual_evidence_cannot_take_over_invalid_line_source");

  // A line stop also releases the cached line owner with the existing neutral protocol.
  Phase5WheelConsumerRegistry stopped_registry{}; grantRegistry(stopped_registry,t);
  Arbiter::State stopped_state{}; stopped_state.session_key=71; auto stopped_i=live(t); lineOn(stopped_i,locked);
  stopped_i.phase5_registry=&stopped_registry;
  auto stopped_active=Arbiter::evaluate(stopped_i,t,stopped_state);
  const uint64_t stopped_token=stopped_active.ownership_token;
  stopped_active=Arbiter::evaluate(stopped_i,t+20'000,stopped_state);
  check(lineOwner(stopped_active,locked) && stopped_active.ownership_token==stopped_token,
        "stopped_case_has_an_active_line_owner_before_stop");
  stopped_i.line_guidance_valid=false; stopped_i.line_stopped=true;
  auto stopped=Arbiter::evaluate(stopped_i,t+40'000,stopped_state);
  check(cleanup(stopped,stopped_token) && stopped.reason==Arbiter::REASON_LINE_STOPPED
        && !stopped.alarm,
        "line_stop_uses_neutral_cleanup_without_loss_alarm");
  check(stopped_registry.ownerToken()==stopped_token && stopped_registry.obligation()==OBLIGATION_OWED,
        "line_stop_preserves_open_consumer_token");

  // Changing sources while a line heading is latched owes the same token cleanup before vision may run.
  Phase5WheelConsumerRegistry switch_registry{}; grantRegistry(switch_registry,t);
  Arbiter::State switch_state{}; switch_state.session_key=71; auto switch_i=live(t); lineOn(switch_i,locked);
  switch_i.phase5_registry=&switch_registry;
  auto switch_active=Arbiter::evaluate(switch_i,t,switch_state);
  const uint64_t switch_token=switch_active.ownership_token;
  switch_active=Arbiter::evaluate(switch_i,t+20'000,switch_state);
  check(lineOwner(switch_active,locked) && switch_active.ownership_token==switch_token,
        "source_switch_case_has_a_stable_line_owner");
  switch_i.line_tracking_enabled=false;
  switch_i.evidence_received=true; switch_i.evidence_fresh=true; switch_i.evidence_valid=true;
  switch_i.evidence_session_matches=true; switch_i.evidence_heading_rad_ned=-0.6f;
  auto source_switch=Arbiter::evaluate(switch_i,t+40'000,switch_state);
  check(cleanup(source_switch,switch_token) && source_switch.reason==Arbiter::REASON_CLEANUP_OWED,
        "line_to_vision_source_switch_spends_existing_neutral_cleanup");
  check(!source_switch.vision_authority && switch_registry.ownerToken()==switch_token
        && switch_registry.obligation()==OBLIGATION_OWED,
        "source_switch_does_not_replace_owner_four_token_with_vision");

  // A mode exit suspends, rather than discards, the line cleanup; returning to the rollout window spends it.
  Phase5WheelConsumerRegistry mode_registry{}; grantRegistry(mode_registry,t);
  Arbiter::State mode_state{}; mode_state.session_key=71; auto mode_i=live(t); lineOn(mode_i,locked);
  mode_i.phase5_registry=&mode_registry;
  auto mode_active=Arbiter::evaluate(mode_i,t,mode_state);
  const uint64_t mode_token=mode_active.ownership_token;
  mode_active=Arbiter::evaluate(mode_i,t+20'000,mode_state);
  check(lineOwner(mode_active,locked) && mode_active.ownership_token==mode_token,
        "mode_exit_case_has_a_stable_line_owner");
  mode_i.auto_enabled=false;
  auto exited=Arbiter::evaluate(mode_i,t+40'000,mode_state);
  check(!exited.authoritative && exited.owner==Arbiter::OWNER_NATIVE
        && exited.cleanup_suspended && !exited.vision_authority
        && mode_registry.obligation()==OBLIGATION_OWED && mode_registry.ownerToken()==mode_token,
        "mode_exit_suspends_and_preserves_line_cleanup_token");
  mode_i.auto_enabled=true; mode_i.line_guidance_valid=true; mode_i.line_heading_rad_ned=locked;
  auto resumed=Arbiter::evaluate(mode_i,t+60'000,mode_state);
  check(cleanup(resumed,mode_token) && resumed.reason==Arbiter::REASON_CLEANUP_OWED,
        "return_from_mode_exit_spends_the_owed_line_cleanup_first");
  check(!resumed.vision_authority && mode_registry.ownerToken()==mode_token,
        "fresh_line_guidance_waits_behind_the_same_cleanup_token");

  // The three authority gates reject line steering even with a valid line sample.
  auto disabled_i=live(t); lineOn(disabled_i,locked); disabled_i.enabled=false;
  Arbiter::State disabled_state{}; disabled_state.session_key=71; auto disabled=Arbiter::evaluate(disabled_i,t,disabled_state);
  check(!disabled.authoritative && disabled.owner!=Arbiter::OWNER_PX4_LINE && !disabled.vision_authority,
        "feature_disabled_rejects_line_owner");
  auto airborne_i=live(t); lineOn(airborne_i,locked); airborne_i.landed=false;
  Arbiter::State airborne_state{}; airborne_state.session_key=71; auto airborne=Arbiter::evaluate(airborne_i,t,airborne_state);
  check(!airborne.authoritative && airborne.owner!=Arbiter::OWNER_PX4_LINE && !airborne.vision_authority,
        "airborne_rejects_line_owner");
  auto manual_i=live(t); lineOn(manual_i,locked); manual_i.manual_override=true;
  Arbiter::State manual_state{}; manual_state.session_key=71; auto manual=Arbiter::evaluate(manual_i,t,manual_state);
  check(manual.authoritative && manual.owner==Arbiter::OWNER_NATIVE
        && manual.reason==Arbiter::REASON_MANUAL_OVERRIDE && !manual.vision_authority,
        "manual_yaw_rejects_line_owner");

  // Even a complete valid visual request cannot be substituted when line mode is selected and its
  // PX4 line guidance is invalid. The selected source fails closed to native.
  auto invalid_i=live(t); lineOn(invalid_i,locked); invalid_i.line_guidance_valid=false;
  invalid_i.line_heading_rad_ned=NAN;
  invalid_i.evidence_received=true; invalid_i.evidence_fresh=true; invalid_i.evidence_valid=true;
  invalid_i.evidence_session_matches=true; invalid_i.evidence_heading_rad_ned=-0.8f;
  Arbiter::State invalid_state{}; invalid_state.session_key=71; auto invalid=Arbiter::evaluate(invalid_i,t,invalid_state);
  check(invalid.authoritative && invalid.owner==Arbiter::OWNER_NATIVE
        && invalid.reason==Arbiter::REASON_LINE_UNAVAILABLE && !invalid.vision_authority
        && std::isnan(invalid.wheel_heading_rad),
        "invalid_line_guidance_refuses_otherwise_valid_visual_takeover");

  std::printf("SUMMARY checks=%d failures=%d\n",checks,failures);
  return failures==0 ? 0 : 1;
}
'''

with tempfile.TemporaryDirectory(prefix="phase5-line-arbitration-") as td:
    source = Path(td) / "phase5_locked_line_arbitration_test.cpp"
    binary = Path(td) / "phase5_locked_line_arbitration_test"
    source.write_text(CPP)
    subprocess.run([
        "g++", "-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror",
        "-I", str(RUNWAY_DIR), "-o", str(binary), str(source),
        str(RUNWAY_DIR / "Phase5Rollout.cpp"),
    ], check=True)
    subprocess.run([str(binary)], check=True)
