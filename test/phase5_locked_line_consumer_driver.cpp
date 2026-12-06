// Isolated real-module test: no simulator, ROS runtime or live flight process.
#define main phase5_existing_binding_main
#include "phase5_navigator_landing_binding_harness.cpp"
#undef main
#define private public
#include "FixedwingAttitudeControl.hpp"
#undef private
#include <cassert>
void g005PublishWheelState(const float yaw_rad, const float vx, const bool landed = true)
{
	g_now += 20'000ull;

	vehicle_attitude_s attitude{};
	attitude.timestamp = g_now;
	attitude.timestamp_sample = g_now;
	const matrix::Quatf q(matrix::Eulerf(0.f, 0.f, yaw_rad));
	q.copyTo(attitude.q);
	sim_publish(ORB_ID(vehicle_attitude), attitude);

	vehicle_status_s status{};
	status.timestamp = g_now;
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	sim_publish(ORB_ID(vehicle_status), status);

	vehicle_control_mode_s control{};
	control.timestamp = g_now;
	control.flag_control_auto_enabled = true;
	sim_publish(ORB_ID(vehicle_control_mode), control);

	vehicle_land_detected_s land{};
	land.timestamp = g_now;
	land.landed = landed;
	sim_publish(ORB_ID(vehicle_land_detected), land);

	// Above the 1 m/s the wheel controller only integrates over, so a cycle that clears the
	// integrator is observable: on a stationary vehicle there would be nothing to clear and the
	// branch would be indistinguishable from one that never ran.
	vehicle_local_position_s local{};
	local.timestamp = g_now;
	local.xy_valid = true;
	local.v_xy_valid = true;
	local.vx = vx;
	sim_publish(ORB_ID(vehicle_local_position), local);

	vehicle_angular_velocity_s rates{};
	rates.timestamp = g_now;
	rates.xyz[2] = 0.1f;
	sim_publish(ORB_ID(vehicle_angular_velocity), rates);

	manual_control_setpoint_s manual{};
	manual.timestamp = g_now;
	manual.yaw = 0.25f;
	sim_publish(ORB_ID(manual_control_setpoint), manual);
}


int main() {
 using namespace runwaytakeoff;
 sim_navigator_reset(); g_now=60000000;
 sim_set_int("FW_W_EN",1); sim_set_float("FW_WR_P",0.5f); sim_set_float("FW_WR_I",0.1f);
 sim_set_float("FW_WR_TC",0.5f); sim_set_float("FW_W_RMAX",30.f);
 auto &registry=phase5WheelConsumerRegistry(); registry.settleProcessIdentity(777);
 FixedwingAttitudeControl wheel;
 g005PublishWheelState(0.5f,3.f,false);
 fixed_wing_runway_control_s frame{}; frame.timestamp=g_now; frame.wheel_steering_neutral=true;
 sim_publish(ORB_ID(fixed_wing_runway_control),frame); wheel.Run();
 assert(wheel._phase5_registration_settled);
 Phase5Rollout::Inputs i{}; i.enabled=i.armed=i.auto_enabled=true; i.landed=false;
 i.prelanding_neutral=i.line_prelanding_window=true;
 i.session_valid=i.session_matches=true; i.session_key=9; i.phase5_registry=&registry;
 i.publisher=Phase5Rollout::PUBLISHER_LANDING;
 i.line_tracking_enabled=true; i.line_guidance_valid=true; i.line_heading_rad_ned=1.f;
 Phase5Rollout::State state{};
 g005PublishWheelState(0.5f,3.f,false);
 auto v=Phase5Rollout::evaluate(i,g_now,state);
 assert(v.owner==Phase5Rollout::OWNER_PX4_LINE && v.frame_purpose==PURPOSE_PHASE5_LINE);
 assert(v.ownership_token!=0 && !v.vision_authority);
 phase5_rollout_status_s status{}; status.timestamp=g_now; status.protocol_version=1;
 status.enabled=status.session_active=status.authoritative=true; status.landed=false;
 status.owner=v.owner; status.frame_purpose=v.frame_purpose; status.ownership_token=v.ownership_token;
 frame.timestamp=g_now; frame.wheel_steering_neutral=false; frame.wheel_steering_enabled=true;
 frame.wheel_steering_heading_rad=v.wheel_heading_rad;
 sim_publish(ORB_ID(phase5_rollout_status),status);sim_publish(ORB_ID(fixed_wing_runway_control),frame);
 wheel.Run();
 assert(wheel._phase5_had_ownership && wheel._phase5_owned_token==v.ownership_token);
 assert(std::fabs(wheel._steering_wheel_yaw_setpoint-1.f)<1e-6f);
 landing_gear_wheel_s report{}; assert(sim_read(ORB_ID(landing_gear_wheel),report));
 assert(report.wheel_consumer_purpose==landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_LINE);
 assert(report.wheel_consumer_owner==Phase5Rollout::OWNER_PX4_LINE);
 assert(registry.obligation()==OBLIGATION_ACTIVE);
 // Real consumer can prepare a heading before the actual PX4 landed flag. Seed a large
 // integrator each time: the prelanding LINE branch must discard it on every run, not once.
 assert(!wheel._landed);
 const uint64_t line_token=v.ownership_token;
 float prepared_integral=0.f;
 for (int cycle=0;cycle<80;cycle++) {
  g005PublishWheelState(0.5f,3.f,false);
  v=Phase5Rollout::evaluate(i,g_now,state);
  assert(v.owner==Phase5Rollout::OWNER_PX4_LINE && v.ownership_token==line_token);
  assert(!v.disarm_ready && !v.vision_authority && !v.wheel_neutral);
  status.timestamp=frame.timestamp=g_now;status.ownership_token=v.ownership_token;
  frame.wheel_steering_heading_rad=v.wheel_heading_rad;
  sim_publish(ORB_ID(phase5_rollout_status),status);sim_publish(ORB_ID(fixed_wing_runway_control),frame);
  wheel._wheel_ctrl._integrator=0.35f;
  wheel.Run();
  assert(!wheel._landed && wheel._phase5_had_ownership);
  prepared_integral=wheel._wheel_ctrl._integrator;
  assert(std::isfinite(prepared_integral) && std::fabs(prepared_integral)<0.01f);
 }
 // The actual landed transition preserves the same owner token and restores normal integration.
 g005PublishWheelState(0.5f,3.f,true);i.landed=true;i.line_prelanding_window=false;
 v=Phase5Rollout::evaluate(i,g_now,state);
 assert(v.owner==Phase5Rollout::OWNER_PX4_LINE && v.ownership_token==line_token && !v.wheel_neutral);
 status.timestamp=frame.timestamp=g_now;status.landed=true;
 sim_publish(ORB_ID(phase5_rollout_status),status);sim_publish(ORB_ID(fixed_wing_runway_control),frame);
 wheel.Run();assert(wheel._landed && wheel._phase5_had_ownership);
 assert(std::fabs(wheel._wheel_ctrl._integrator)>std::fabs(prepared_integral));
 // Broken frame identity must release the line exactly as it releases visual ownership.
 g005PublishWheelState(0.5f,3.f);frame.timestamp=g_now;status.timestamp=g_now-1;
 sim_publish(ORB_ID(phase5_rollout_status),status);sim_publish(ORB_ID(fixed_wing_runway_control),frame);
 wheel.Run(); assert(!wheel._phase5_had_ownership);
 assert(sim_read(ORB_ID(landing_gear_wheel),report));
 assert(report.wheel_consumer_purpose==landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP);
 assert(report.wheel_consumer_owner==Phase5Rollout::OWNER_PX4_LINE);
 CleanupReceipt receipt{}; receipt.owner_token=report.wheel_consumer_owner_token;
 receipt.process_id=report.wheel_consumer_process_id;receipt.consumer_instance=report.wheel_consumer_instance;
 receipt.owner=report.wheel_consumer_owner;receipt.result=report.wheel_consumer_result;
 uint8_t refusal=REGISTRY_OK; assert(registry.recordReceipt(receipt,g_now,refusal));
 assert(registry.obligation()==OBLIGATION_CLOSED_ACK);
 // Execute the actual manager adapter as well: a valid current-flight LAND target admits
 // prelanding PX4 heading while the independent visual landing gate remains closed.
 sim_set_int("P5R_EN",1);sim_set_int("P5R_LINE_EN",1);
 sim_set_float("P5R_LINE_T",3.f);sim_set_float("P5R_LINE_ANG",10.f);
 FixedWingModeManager manager;
 manager._px4_boot_nonce=777;
 auto &session=const_cast<LandingSession::Record&>(manager._landing_session.record());
 session.valid=session.handoff_valid=true;session.px4_boot_nonce=777;session.armed_session_id=9;
 session.handoff_timestamp=g_now-1'000'000;session.handoff_heading_rad_ned=1.f;
 manager._control_mode.flag_armed=manager._control_mode.flag_control_auto_enabled=true;
 manager._landed=false;manager._landed_timestamp=g_now;manager._attitude_timestamp=g_now;
 manager._yaw=0.5f;
 manager._local_pos.timestamp_sample=g_now;manager._local_pos.xy_valid=true;
 manager._local_pos.v_xy_valid=true;manager._local_pos.vx=3.f;
 manager._local_pos.x=8.f;manager._local_pos.y=3.f;
 manager._local_pos.xy_global=true;manager._local_pos.ref_timestamp=g_now;
 manager._local_pos.ref_lat=47.397;manager._local_pos.ref_lon=8.545;
 manager._local_pos.heading_good_for_control=true;
 manager._pos_sp_triplet.current.valid=true;
 manager._pos_sp_triplet.current.type=position_setpoint_s::SETPOINT_TYPE_LAND;
 manager._control_mode_current=FixedWingModeManager::FW_POSCTRL_MODE_AUTO_LANDING_STRAIGHT;
 phase5_landing_target_s target{};target.timestamp=g_now;
 target.enabled=target.valid=target.locked=target.pattern_present=true;
 target.protocol_version=phase5_landing_target_s::PROTOCOL_VERSION;
 target.px4_boot_nonce=777;target.armed_session_id=9;target.handoff_timestamp=session.handoff_timestamp;
 target.effective_land_latitude_deg=47.397;target.effective_land_longitude_deg=8.545;
 target.mission_id=42;mission_s mission{};mission.mission_id=42;
 sim_publish(ORB_ID(mission),mission);sim_publish(ORB_ID(phase5_landing_target),target);
 manager.update_phase5_rollout(g_now);
 assert(!manager._phase5_evidence_verdict.landing_eligible);
 assert(manager._phase5_line_verdict.valid);
 assert(std::fabs(manager._phase5_line_verdict.heading-1.f)<1e-6f);
 assert(manager._phase5_rollout_verdict.owner==Phase5Rollout::OWNER_PX4_LINE);
 assert(!manager._phase5_rollout_verdict.vision_authority && !manager._phase5_rollout_verdict.disarm_ready);
 // Expired local samples cannot keep the prepared heading alive; the same real manager
 // marks the already-published owner owed and emits the existing neutral cleanup.
 g_now+=300'000;manager._landed_timestamp=g_now;manager._attitude_timestamp=g_now;
 target.timestamp=g_now;sim_publish(ORB_ID(phase5_landing_target),target);
 manager.update_phase5_rollout(g_now);
 assert(!manager._phase5_line_verdict.valid);
 assert(manager._phase5_rollout_verdict.wheel_neutral);
 assert(manager._phase5_rollout_verdict.owner==Phase5Rollout::OWNER_NEUTRAL_RESET);
 std::printf("PASS: real PX4 manager prelanding gate, visual isolation, stale-position cleanup; consumer no-windup, landed continuity and frame-binding cleanup\n");
 return 0;
}
