// Drive the real Mission through the existing topic/dataman fixture.
#define main phase5_binding_original_main
#include "phase5_navigator_landing_binding_harness.cpp"
#undef main
#include <uORB/topics/mavlink_log.h>

void preparationCase(const char *label, bool airborne, bool invalid, bool stale, bool handoff,
                     bool phase3_enabled, bool runway_enabled, bool capture, bool first_item,
                     bool takeoff_item, bool allow)
{
    g_scenario_label = label;
    Setup s{};
    setAnchor(s.decl, 800.0, 0.0);
    s.pattern.loiter_north_m = 700.0;
    s.pattern.land_north_m = -100.0;
    armScenario(s);
    sim_set_int("G3_ALIGN_EN", phase3_enabled ? 1 : 0);
    sim_set_int("RWTO_TKOFF", runway_enabled ? 1 : 0);
    auto record = sessionRecord(s);
    record.valid = false;
    record.state = invalid ? phase5_session_record_s::STATE_INVALID : phase5_session_record_s::STATE_ARMED;
    record.reason = invalid ? phase5_session_record_s::REASON_CHAIN_EXIT : phase5_session_record_s::REASON_NONE;
    record.pre_arm_valid = capture;
    record.handoff_valid = handoff;
    record.handoff_timestamp = handoff ? g_now : 0;
    record.timestamp = stale ? g_now - 600000 : g_now;
    record.px4_boot_nonce = 0;
    sim_publish(ORB_ID(phase5_session_record), record);
    vehicle_land_detected_s landed{};
    landed.timestamp = g_now;
    landed.landed = !airborne;
    landed.maybe_landed = !airborne;
    landed.ground_contact = !airborne;
    sim_publish(ORB_ID(vehicle_land_detected), landed);
    HarnessMission mode(g_nav);
    mission_s mission{};
    publishMission(s, mission);
    const int index = first_item ? 0 : 1;
    auto takeoff = waypointItem(2500., 0., 120.);
    takeoff.nav_cmd = takeoff_item ? NAV_CMD_TAKEOFF : NAV_CMD_WAYPOINT;
    writeMissionItem(index, takeoff);
    mission.current_seq = index;
    sim_publish(ORB_ID(mission), mission);
    navigatorIteration(mode, false);
    navigatorIteration(mode, true);
    cycle(mode);
    auto it = topics().find(topicId(ORB_ID(mavlink_log)));
    if(it != topics().end()) { mavlink_log_s msg{}; std::memcpy(&msg,it->second.data.data(),sizeof(msg)); std::printf("LOG %s valid=%d warning=%d: %s\n",label,g_nav->get_mission_result()->valid,g_nav->get_mission_result()->warning,msg.text); }
    const auto *triplet = g_nav->get_position_setpoint_triplet();
    const bool got_takeoff = triplet->current.valid && triplet->current.type == position_setpoint_s::SETPOINT_TYPE_TAKEOFF;
    check(scoped("only_initial_preparation"), got_takeoff == allow, "takeoff=%d expected=%d", got_takeoff, allow);
    check(scoped("no_unvalidated_lookahead"), !triplet->next.valid, "next=%d", triplet->next.valid);
    const auto target = publishedTarget();
    int32_t ga{}, rw{}; param_get(param_find("G3_ALIGN_EN"), &ga); param_get(param_find("RWTO_TKOFF"), &rw);
    std::printf("DIAG %s seq=%d cmd=%u type=%u valid=%d reason=%s ga=%d rw=%d now=%llu record=%llu\n", label, mode.state().current_seq, mode.current_item().nav_cmd, triplet->current.type, triplet->current.valid, target.reason_token, ga, rw, (unsigned long long)g_now, (unsigned long long)record.timestamp);
    check(scoped("actual_release_still_blocked"), !target.valid && runwaytakeoff::Phase5LandingPlan::groundReleaseBlocked(target.enabled, true, target.valid), "valid=%d", target.valid);
}
void armPublicationRace(bool timeout, bool missing_capture)
{
    g_scenario_label = timeout ? "arm_wait_timeout" : missing_capture ? "arm_missing_capture" : "arm_wait_recovery";
    Setup s{};
    setAnchor(s.decl, 800., 0.);
    s.pattern.loiter_north_m = 700.; s.pattern.land_north_m = -100.;
    armScenario(s);
    sim_set_int("G3_ALIGN_EN",1); sim_set_int("RWTO_TKOFF",1);
    auto record = sessionRecord(s);
    record.state = phase5_session_record_s::STATE_IDLE;
    record.reason = phase5_session_record_s::REASON_NONE;
    record.valid = false; record.armed_session_id = 0; record.px4_boot_nonce = 0;
    record.pre_arm_valid = false; record.origin_valid = false; record.handoff_valid = false;
    record.handoff_timestamp = 0; record.timestamp = g_now;
    sim_publish(ORB_ID(phase5_session_record),record);
    vehicle_land_detected_s landed{};
    landed.timestamp = g_now; landed.landed = true; landed.ground_contact = true;
    sim_publish(ORB_ID(vehicle_land_detected),landed);
    HarnessMission mode(g_nav);
    mission_s mission{}; publishMission(s,mission);
    auto takeoff = waypointItem(2500.,0.,120.); takeoff.nav_cmd = NAV_CMD_TAKEOFF;
    writeMissionItem(0,takeoff); mission.current_seq = 0; sim_publish(ORB_ID(mission),mission);
    navigatorIteration(mode,false); navigatorIteration(mode,true); cycle(mode);
    auto *triplet = g_nav->get_position_setpoint_triplet();
    check(scoped("wait_does_not_end_mission"), !g_nav->get_mission_result()->finished && mode.current_item().nav_cmd==NAV_CMD_TAKEOFF,"finished=%d cmd=%u",g_nav->get_mission_result()->finished,mode.current_item().nav_cmd);
    check(scoped("wait_commands_no_motion"), !triplet->current.valid && !triplet->next.valid,"current=%d next=%d",triplet->current.valid,triplet->next.valid);
    g_now += timeout ? 600000 : 16000;
    if(!timeout) {
        record.state = phase5_session_record_s::STATE_ARMED; record.armed_session_id=1;
        record.pre_arm_valid = !missing_capture; record.origin_valid=!missing_capture;
    }
    record.timestamp=g_now; sim_publish(ORB_ID(phase5_session_record),record);
    cycle(mode);
    triplet=g_nav->get_position_setpoint_triplet();
    const bool takeoff_ready=triplet->current.valid && triplet->current.type==position_setpoint_s::SETPOINT_TYPE_TAKEOFF;
    check(scoped("actual_arm_controls_preparation"),takeoff_ready==(!timeout && !missing_capture),"takeoff=%d timeout=%d missing=%d",takeoff_ready,timeout,missing_capture);
    check(scoped("no_unverified_landing"),!triplet->next.valid && !publishedTarget().valid,"next=%d geometry=%d",triplet->next.valid,publishedTarget().valid);
    if(timeout || missing_capture) check(scoped("invalid_wait_ends_in_refusal"),g_nav->get_mission_result()->finished,"finished=%d",g_nav->get_mission_result()->finished);
}

int main()
{
    sim_navigator_reset();
    preparationCase("initial", false,false,false,false,true,true,true,true,true,true);
    preparationCase("airborne", true,false,false,false,true,true,true,true,true,false);
    preparationCase("invalid", false,true,false,false,true,true,true,true,true,false);
    preparationCase("stale", false,false,true,false,true,true,true,true,true,false);
    preparationCase("handoff", false,false,false,true,true,true,true,true,true,false);
    preparationCase("phase3_disabled", false,false,false,false,false,true,true,true,true,false);
    preparationCase("runway_disabled", false,false,false,false,true,false,true,true,true,false);
    preparationCase("capture_missing", false,false,false,false,true,true,false,true,true,false);
    preparationCase("later_item", false,false,false,false,true,true,true,false,true,false);
    preparationCase("waypoint", false,false,false,false,true,true,true,true,false,false);
    armPublicationRace(false,false);
    armPublicationRace(true,false);
    armPublicationRace(false,true);
    scenario_refusal_flight();
    scenario_gate_refused();
    std::printf("SUMMARY checks=%d failures=%d\n",g_checks,g_failures);
    return g_failures ? 1 : 0;
}
