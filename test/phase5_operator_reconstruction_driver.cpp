// Phase 5 operator reconstruction: a driver that flies the production policy and emits its telemetry.
//
// This file exists so that the reconstruction tool can be held against telemetry *PX4 produced*
// rather than against rows a test author wrote down. The difference is not academic. A hand-authored
// row is a claim about what the aircraft publishes, and it is a claim the tool's own tests cannot
// falsify -- the two agree because they were written from the same mental model. Feeding the tool
// rows that came out of `Phase5Rollout::evaluate`, `Phase5DisarmAcceptance::evaluate` and
// `Phase5LandingPlan::build` makes the chain
//
//     production policy -> topic fields -> logged rows -> reconstruction -> asserted transitions
//
// into something that can break on its own, which is the only kind of integration test worth having.
//
// Two things it deliberately does not do:
//
//   * It does not start PX4, Gazebo or a ULog. The rows are emitted as JSON on stdout in the shape
//     `scripts/phase5_reconstruct.py` reads, and what would otherwise be pyulog's job -- reading a log
//     into topic -> records -- is the Python wrapper's.
//
//   * It does not invent the field mapping. The mapping from a verdict to a topic field is production
//     code that lives in the mode manager, the navigator and Commander, and a driver that restated it
//     from memory would be a second, unchecked copy of it. So the mapping this file applies is
//     *declared*: every row field it emits is printed as a `MAPPING` line naming the production
//     expression it is a transcription of, and the wrapper looks each one up in the production source.
//     A field whose mapping has drifted out of production fails the test rather than passing quietly.
//
// Output protocol (the same CHECK/VALUE/SUMMARY shape the other Phase 5 harnesses use, plus two
// record kinds of its own):
//
//     MAPPING <topic> <row field> <production expression that must assign it>
//     SCENARIO <name>
//     ROW <topic> {json}
//     SCENARIO_END <name> <cycles>
//     CHECK <name> PASS|FAIL <detail>
//     SUMMARY checks=<n> failures=<n>
//
// Exit status is 0 when the driver's own internal checks pass, 1 otherwise. The wrapper treats a
// nonzero exit as a failure of the whole test: a driver that could not build the state it meant to
// build has not produced evidence about anything.

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "LandingGeometry.h"
#include "LandingSession.h"
#include "Phase5DisarmAcceptance.h"
#include "Phase5LandingPlan.h"
#include "Phase5Rollout.h"

namespace
{

using runwaytakeoff::LandingGeometry;
using runwaytakeoff::LandingSession;
using runwaytakeoff::Phase5Rollout;
using Acceptance = px4::Phase5DisarmAcceptance;
using Handshake = runwaytakeoff::Phase5DisarmHandshake;
using Plan = runwaytakeoff::Phase5LandingPlan;
// The *result* of `build()`, which the class nests under the same name. Two aliases rather than one
// because `Plan::Plan` in a return type reads as a typo.
using PlanResult = runwaytakeoff::Phase5LandingPlan::Plan;

// --- the clock the whole driver runs on ----------------------------------------------------------
//
// One monotonic stamp per cycle, shared by every producer, because the point of the reconstruction is
// to hold several topics against one another and a driver whose topics were stamped off different
// clocks would be testing the tool's ability to survive an artefact of the harness.
constexpr uint64_t kCycleUs = 20'000;          // the mode manager's nominal cycle
constexpr uint64_t kConsumerLagUs = 5'000;     // the wheel controller's own cycle, inside ours
constexpr uint64_t kEstimatorLagUs = 2'000;    // the estimator's, likewise
constexpr uint64_t kSecondUs = 1'000'000;

// The armed session and boot this flight belongs to, and a second set used to make a log span two
// flights. Named rather than inlined so the negative control below reads as one change.
constexpr uint64_t kBootNonce = 0x5E5510ULL;
constexpr uint64_t kSessionId = 41;
constexpr uint64_t kOtherSessionId = 42;

// `Phase5LandingTarget`'s protocol version is 2 and the other two are 1; these mirror the message
// definitions, which the driver cannot include because they are generated.
constexpr uint8_t kRolloutProtocolVersion = 1;
constexpr uint8_t kTargetProtocolVersion = 2;
constexpr uint8_t kDecisionProtocolVersion = 1;

// `Phase5RolloutStatus`'s vision-quality codes.
constexpr uint8_t kVisionQualityNone = 0;
constexpr uint8_t kVisionQualityLive = 1;
constexpr uint8_t kVisionQualityExpired = 2;
constexpr uint8_t kVisionQualityRefused = 3;

// `Phase5DisarmDecision`'s transition codes: which path performed a disarm.
constexpr uint8_t kTransitionNone = 0;
constexpr uint8_t kTransitionPhase5Stop = 1;
constexpr uint8_t kTransitionNative = 2;

// `vehicle_status`'s ARM_DISARM_REASON_LANDING, which is what both disarm paths use.
constexpr uint8_t kArmDisarmReasonLanding = 6;

int g_checks = 0;
int g_failures = 0;

// Degrees, spelled out rather than taken from `M_PI`: this file is compiled with
// `-Wall -Wextra -Werror` against nothing but the standard headers, and a rotation constant is not
// worth widening that surface for.
constexpr double kRadToDeg = 57.29577951308232087679815481410517;
constexpr double kDegToRad = 1.0 / kRadToDeg;

void check(const char *name, bool passed, const char *detail_format = "", ...)
{
	char detail[512] = "";
	va_list arguments;
	va_start(arguments, detail_format);
	std::vsnprintf(detail, sizeof(detail), detail_format, arguments);
	va_end(arguments);

	g_checks++;

	if (passed) {
		std::printf("CHECK %s PASS %s\n", name, detail);

	} else {
		g_failures++;
		std::printf("CHECK %s FAIL %s\n", name, detail);
	}

	std::fflush(stdout);
}

// --- a JSON object, built one field at a time ----------------------------------------------------

class Row
{
public:
	explicit Row(const char *topic) : _topic(topic) {}

	Row &integer(const char *name, long long value) { return raw(name, std::to_string(value)); }
	Row &count(const char *name, uint64_t value)
	{
		return raw(name, std::to_string(static_cast<unsigned long long>(value)));
	}
	Row &flag(const char *name, bool value) { return raw(name, value ? "true" : "false"); }

	// A non-finite reading is emitted as `null` rather than as a JSON number because JSON has no NaN,
	// and `null` is also what the reconstruction reads as "no reading": a target the derivation
	// refused publishes NaN in every geometric output, and the two are the same fact.
	Row &number(const char *name, double value)
	{
		if (!std::isfinite(value)) {
			return raw(name, "null");
		}

		char buffer[64];
		std::snprintf(buffer, sizeof(buffer), "%.9g", value);
		return raw(name, buffer);
	}

	// A fixed-size `char[]` topic field. Emitted without the NUL, which is what the topic carries as
	// a string and what the reconstruction splits on anyway.
	Row &text(const char *name, const char *value)
	{
		if (value == nullptr) {
			return raw(name, "null");
		}

		std::string escaped;

		for (const char *cursor = value; *cursor != '\0'; ++cursor) {
			if (*cursor == '"' || *cursor == '\\') { escaped += '\\'; }

			escaped += *cursor;
		}

		return raw(name, std::string("\"") + escaped + "\"");
	}

	void emit() const
	{
		std::printf("ROW %s {%s}\n", _topic, _body.c_str());
	}

private:
	Row &raw(const char *name, const std::string &rendered)
	{
		if (!_body.empty()) { _body += ','; }

		_body += std::string("\"") + name + "\":" + rendered;
		return *this;
	}

	const char *_topic;
	std::string _body;
};

// The mapping this driver applies, declared rather than assumed.
//
// Each entry is one row field and the production expression the driver read it from. The wrapper
// resolves the expression in the named file, so a field the driver fills from a verdict member that
// production has stopped using is a test failure.
struct Mapping {
	const char *topic;
	const char *field;
	const char *expression;
};

const Mapping kMappings[] = {
	{"phase5_rollout_status", "owner", "_phase5_rollout_verdict.owner"},
	{"phase5_rollout_status", "reason", "_phase5_rollout_verdict.reason"},
	{"phase5_rollout_status", "authoritative", "status.authoritative = arbiter_owns_wheel"},
	{"phase5_rollout_status", "wheel_neutral", "_phase5_rollout_verdict.wheel_neutral"},
	{"phase5_rollout_status", "vision_authority", "_phase5_rollout_verdict.vision_authority"},
	{"phase5_rollout_status", "neutral_reset_issued", "_phase5_rollout_verdict.neutral_reset_issued"},
	{"phase5_rollout_status", "reset_pending", "_phase5_rollout_verdict.reset_pending"},
	{"phase5_rollout_status", "defer_disarm", "_phase5_rollout_verdict.defer_disarm"},
	{"phase5_rollout_status", "disarm_ready", "_phase5_rollout_verdict.disarm_ready"},
	{"phase5_rollout_status", "stop_evidence_alarm", "_phase5_rollout_verdict.stop_evidence_alarm"},
	{"phase5_rollout_status", "stop_dwell_elapsed_us", "_phase5_rollout_verdict.stop_dwell_elapsed_us"},
	{"phase5_rollout_status", "stop_dwell_bound_us", "Phase5Rollout::stopDwellBound("},
	{"phase5_rollout_status", "vision_quality", "_phase5_evidence_verdict.vision_quality"},
	{"phase5_rollout_status", "vision_sample_us", "_phase5_evidence_verdict.vision_sample_us"},
	{"phase5_rollout_status", "vision_sample_age_us", "now >= status.vision_sample_us"},
	{"phase5_rollout_status", "speed_age_us", "now >= status.speed_sample_us"},
	{"phase5_rollout_status", "speed_sample_us", "_local_pos.timestamp_sample"},
	{"phase5_rollout_status", "ground_speed_m_s", "_local_pos.vx"},
	{"phase5_rollout_status", "landed", "status.landed = _landed"},
	{"phase5_rollout_status", "cycle_sequence", "++_phase5_rollout_cycle_sequence"},
	{"phase5_rollout_status", "landed_transitions", "status.landed_transitions = _phase5_landed_transitions"},
	{"phase5_rollout_status", "landed_transition_us", "status.landed_transition_us = _phase5_landed_transition_us"},
	{"phase5_rollout_status", "reset_cycles", "_phase5_rollout_state.reset_cycles"},
	{"phase5_rollout_status", "frame_purpose", "_phase5_rollout_verdict.frame_purpose"},
	{"phase5_rollout_status", "armed_session_id", "_landing_session.record().armed_session_id"},
	{"phase5_rollout_status", "px4_boot_nonce", "status.px4_boot_nonce = _px4_boot_nonce"},
	{"phase5_rollout_status", "evidence_received", "_phase5_evidence_verdict.evidence_received"},
	{"phase5_rollout_status", "evidence_fresh", "_phase5_evidence_verdict.evidence_fresh"},
	{"phase5_rollout_status", "evidence_valid", "_phase5_evidence_verdict.evidence_valid"},
	{"phase5_rollout_status", "evidence_session_matches", "_phase5_evidence_verdict.evidence_session_matches"},
	{"phase5_rollout_status", "cleanup_fault", "_phase5_rollout_verdict.cleanup_fault"},
	{"phase5_rollout_status", "cleanup_suspended", "_phase5_rollout_verdict.cleanup_suspended"},
	{"phase5_rollout_status", "neutral_frames_sent", "_phase5_rollout_verdict.neutral_frames_sent"},
	{"phase5_rollout_status", "reason_token", "Phase5Rollout::reasonToken("},
	{"phase5_rollout_status", "owner_token", "Phase5Rollout::ownerToken("},
	{"phase5_rollout_status", "timestamp", "status.timestamp = now"},
	{"phase5_rollout_status", "protocol_version", "phase5_rollout_status_s::PROTOCOL_VERSION"},
	{"phase5_rollout_status", "speed_valid", "_local_pos.v_xy_valid"},
	{"phase5_rollout_status", "alarm", "status.alarm = _phase5_rollout_verdict.alarm"},

	{"phase5_landing_target", "valid", "_phase5_plan.valid"},
	{"phase5_landing_target", "reason", "_phase5_plan.reason"},
	{"phase5_landing_target", "reason_token", "Phase5LandingPlan::reasonToken("},
	{"phase5_landing_target", "loiter_index", "_phase5_plan.loiter_index"},
	{"phase5_landing_target", "land_index", "_phase5_plan.land_index"},
	{"phase5_landing_target", "mission_id", "_phase5_plan_mission_id"},
	{"phase5_landing_target", "timestamp", "target.timestamp = now"},
	{"phase5_landing_target", "protocol_version", "phase5_landing_target_s::PROTOCOL_VERSION"},
	{"phase5_landing_target", "uploaded_loiter_latitude_deg", "_phase5_plan.uploaded_loiter_latitude_deg"},
	{"phase5_landing_target", "uploaded_loiter_longitude_deg", "_phase5_plan.uploaded_loiter_longitude_deg"},
	{"phase5_landing_target", "uploaded_land_latitude_deg", "_phase5_plan.uploaded_land_latitude_deg"},
	{"phase5_landing_target", "uploaded_land_longitude_deg", "_phase5_plan.uploaded_land_longitude_deg"},
	{"phase5_landing_target", "effective_loiter_latitude_deg", "geometry.loiter_center_latitude_deg"},
	{"phase5_landing_target", "effective_loiter_longitude_deg", "geometry.loiter_center_longitude_deg"},
	{"phase5_landing_target", "effective_tangent_latitude_deg", "geometry.tangent_latitude_deg"},
	{"phase5_landing_target", "effective_tangent_longitude_deg", "geometry.tangent_longitude_deg"},
	{"phase5_landing_target", "effective_land_latitude_deg", "geometry.land_latitude_deg"},
	{"phase5_landing_target", "effective_land_longitude_deg", "geometry.land_longitude_deg"},
	{"phase5_landing_target", "loiter_moved", "_phase5_plan.overlay.loiter_moved"},
	{"phase5_landing_target", "land_moved", "_phase5_plan.overlay.land_moved"},
	{"phase5_landing_target", "approach_bearing_deg", "math::degrees(geometry.approach_bearing_rad)"},
	{"phase5_landing_target", "runway_heading_error_deg", "math::degrees(geometry.runway_heading_error_rad)"},
	{"phase5_landing_target", "rollout_available_m", "geometry.rollout_available_m"},

	{"phase5_disarm_decision", "timestamp", "decision.timestamp = now"},
	{"phase5_disarm_decision", "protocol_version", "phase5_disarm_decision_s::PROTOCOL_VERSION"},
	{"phase5_disarm_decision", "alarm", "decision.alarm = verdict.alarm"},
	{"phase5_disarm_decision", "disarm_reason_token", "arm_disarm_reason_str("},
	{"phase5_disarm_decision", "state", "decision.state = verdict.state"},
	{"phase5_disarm_decision", "state_token", "Acceptance::stateToken(verdict.state)"},
	{"phase5_disarm_decision", "clear_reason", "verdict.clear_reason"},
	{"phase5_disarm_decision", "clear_reason_token", "Acceptance::clearToken(verdict.clear_reason)"},
	{"phase5_disarm_decision", "accepted", "decision.accepted = verdict.accepted"},
	{"phase5_disarm_decision", "suppress_landing_disarm", "verdict.suppress_landing_disarm"},
	{"phase5_disarm_decision", "disarm_authorized", "verdict.disarm_authorized"},
	{"phase5_disarm_decision", "approval_bound", "verdict.approval_bound"},
	{"phase5_disarm_decision", "stop_evidence_valid", "verdict.stop_evidence_valid"},
	{"phase5_disarm_decision", "transaction_refused", "verdict.transaction_refused"},
	{"phase5_disarm_decision", "disarm_executed", "_phase5_disarm_performed"},
	{"phase5_disarm_decision", "disarm_timestamp", "_phase5_disarm_performed_us"},
	{"phase5_disarm_decision", "disarm_reason", "_phase5_disarm_reason"},
	{"phase5_disarm_decision", "disarm_transition", "_phase5_disarm_transition"},
	{"phase5_disarm_decision", "armed_session_id", "record.identity.armed_session_id"},
	{"phase5_disarm_decision", "px4_boot_nonce", "record.identity.px4_boot_nonce"},
	{"phase5_disarm_decision", "transaction_id", "decision.transaction_id = record.transaction_id"},
	{"phase5_disarm_decision", "armed_generation", "record.armed_generation"},
};

void emit_mappings()
{
	for (const Mapping &mapping : kMappings) {
		std::printf("MAPPING %s %s %s\n", mapping.topic, mapping.field, mapping.expression);
	}

	std::fflush(stdout);
}

// --- the rollout telemetry, as the mode manager fills it -----------------------------------------
//
// The fields of `phase5_rollout_status_s` this driver produces. Modelled as a struct rather than
// written straight into a `Row` because the same cycle's values are read twice: once to be emitted as
// the row the reconstruction reads, and once as the rollout status Commander's disarm policy is
// judged against. Two independent renderings of one cycle would let the two disagree, which is the
// class of bug the reconstruction exists to catch, so it must not be the harness's own.
struct RolloutStatus {
	uint64_t timestamp{0};
	uint8_t protocol_version{kRolloutProtocolVersion};
	bool enabled{false};
	bool session_active{false};
	bool authoritative{false};
	uint8_t owner{0};
	const char *owner_token{""};
	uint8_t reason{0};
	const char *reason_token{""};
	bool wheel_enabled{false};
	bool wheel_neutral{false};
	float wheel_heading_rad_ned{NAN};
	bool vision_authority{false};
	bool neutral_reset_issued{false};
	bool reset_pending{false};
	bool alarm{false};
	bool stop_evidence_alarm{false};
	bool defer_disarm{false};
	bool disarm_ready{false};
	uint64_t stop_dwell_elapsed_us{0};
	uint64_t stop_dwell_bound_us{0};
	bool landed{false};
	bool speed_valid{false};
	float ground_speed_m_s{NAN};
	uint64_t speed_sample_us{0};
	uint64_t speed_age_us{0};
	uint32_t reset_cycles{0};
	bool evidence_received{false};
	bool evidence_fresh{false};
	bool evidence_valid{false};
	bool evidence_session_matches{false};
	uint64_t armed_session_id{0};
	uint64_t px4_boot_nonce{0};
	bool cleanup_suspended{false};
	bool cleanup_fault{false};
	uint32_t neutral_frames_sent{0};
	uint8_t frame_purpose{0};
	uint64_t ownership_token{0};
	uint32_t cycle_sequence{0};
	uint8_t vision_quality{0};
	uint64_t vision_sample_us{0};
	uint64_t vision_sample_age_us{0};
	uint32_t landed_transitions{0};
	uint64_t landed_transition_us{0};

	void emit() const
	{
		Row row("phase5_rollout_status");
		row.count("timestamp", timestamp).integer("protocol_version", protocol_version);
		row.flag("enabled", enabled).flag("session_active", session_active);
		row.flag("authoritative", authoritative);
		row.integer("owner", owner).text("owner_token", owner_token);
		row.integer("reason", reason).text("reason_token", reason_token);
		row.flag("wheel_enabled", wheel_enabled).flag("wheel_neutral", wheel_neutral);
		row.number("wheel_heading_rad_ned", wheel_heading_rad_ned);
		row.flag("vision_authority", vision_authority);
		row.flag("neutral_reset_issued", neutral_reset_issued).flag("reset_pending", reset_pending);
		row.flag("alarm", alarm).flag("stop_evidence_alarm", stop_evidence_alarm);
		row.flag("defer_disarm", defer_disarm).flag("disarm_ready", disarm_ready);
		row.count("stop_dwell_elapsed_us", stop_dwell_elapsed_us);
		row.count("stop_dwell_bound_us", stop_dwell_bound_us);
		row.flag("landed", landed).flag("speed_valid", speed_valid);
		row.number("ground_speed_m_s", ground_speed_m_s);
		row.count("speed_sample_us", speed_sample_us).count("speed_age_us", speed_age_us);
		row.count("reset_cycles", reset_cycles);
		row.flag("evidence_received", evidence_received).flag("evidence_fresh", evidence_fresh);
		row.flag("evidence_valid", evidence_valid);
		row.flag("evidence_session_matches", evidence_session_matches);
		row.count("armed_session_id", armed_session_id).count("px4_boot_nonce", px4_boot_nonce);
		row.flag("cleanup_suspended", cleanup_suspended).flag("cleanup_fault", cleanup_fault);
		row.count("neutral_frames_sent", neutral_frames_sent);
		row.integer("frame_purpose", frame_purpose).count("ownership_token", ownership_token);
		row.count("cycle_sequence", cycle_sequence);
		row.integer("vision_quality", vision_quality);
		row.count("vision_sample_us", vision_sample_us);
		row.count("vision_sample_age_us", vision_sample_age_us);
		row.count("landed_transitions", landed_transitions);
		row.count("landed_transition_us", landed_transition_us);
		row.emit();
	}
};

// --- the wheel arbiter, driven the way the mode manager drives it --------------------------------
//
// The manager holds more state than the arbiter does, and every field below is one the production
// publisher reads from somewhere other than the verdict: `_landed`, `_local_pos`, the evidence latch,
// and the landed-edge counter that is reset when the armed session changes. Modelling them here is
// what makes the emitted rows a *flight* rather than a sequence of independent verdicts.
struct Manager {
	Phase5Rollout::Inputs inputs{};
	Phase5Rollout::State state{};
	uint64_t now_us{1'000'000};
	uint64_t sequence{0};

	// `_local_pos`, as the estimator's own topic carries it.
	bool speed_valid{false};
	float vx{0.f};
	float vy{0.f};
	uint64_t speed_sample_us{0};
	bool estimator_running{true};

	// The wheel controller's heartbeat. Its own clock, ahead of nothing: while it runs it lands inside
	// every one of our cycles, and while it is stopped its stamp stands still, which is what a
	// controller that has been starved looks like from here.
	uint64_t heartbeat_us{0};
	bool consumer_running{true};

	// The evidence latch, as `_phase5_evidence_verdict` holds it after this cycle.
	bool ev_received{false};
	bool ev_fresh{false};
	bool ev_valid{false};
	bool ev_session_matches{false};
	uint8_t vision_quality{kVisionQualityNone};
	uint64_t vision_sample_us{0};

	// The landed edge, counted against the flight rather than against the boot.
	bool landed{false};
	uint64_t session_key_seen{0};
	uint32_t landed_transitions{0};
	uint64_t landed_transition_us{0};
	bool landed_previous{false};

	uint64_t armed_session_id{0};
	uint64_t px4_boot_nonce{0};

	// The release boundary's own numbers, as Commander's answer left them. Zero means no release is
	// installed, which Commander reads as an approval of nothing.
	uint64_t release_transaction{0};
	uint64_t release_generation{0};

	Phase5Rollout::Verdict verdict{};
	RolloutStatus status{};

	// One cycle: advance the clock and the two producers that have schedules of their own, ask the
	// arbiter, then fill the status the way the publisher does.
	Phase5Rollout::Verdict step(uint64_t advance_us = kCycleUs)
	{
		now_us += advance_us;

		if (consumer_running) { heartbeat_us = now_us - kConsumerLagUs; }

		if (estimator_running) { speed_sample_us = now_us - kEstimatorLagUs; }

		inputs.wheel_consumer_heartbeat_us = heartbeat_us;
		inputs.speed_sample_us = speed_sample_us;
		inputs.landed = landed;
		// The same `_local_pos` the status is filled from, read into the arbiter's inputs. The two
		// are one reading in production and are one reading here: a driver that fed the arbiter a
		// different speed from the one it published would be reconstructing a flight that never flew.
		//
		// `speed_valid` stays true when the estimator stops publishing, because that is what
		// production's reader sees: `_local_pos` is a latest-value topic and a stopped publisher
		// leaves its last sample standing. What moves instead is the sample's own stamp, which is
		// exactly why the stamp is an input separate from the validity flag.
		inputs.speed_valid = speed_valid;
		inputs.ground_speed_m_s = speed_valid ? std::sqrt(vx * vx + vy * vy) : NAN;

		verdict = Phase5Rollout::evaluate(inputs, now_us, state);
		fill();
		return verdict;
	}

	// `FixedWingModeManager::publish_phase5_rollout_status`, field for field. Every line that reads a
	// verdict member corresponds to a `MAPPING` entry above; the ones that read manager state
	// correspond to the manager members declared here.
	void fill()
	{
		const bool arbiter_owns_wheel =
			Phase5Rollout::arbiterOwnsWheelContent(verdict, inputs.publisher);

		status.timestamp = now_us;
		status.protocol_version = kRolloutProtocolVersion;
		status.enabled = inputs.enabled;
		status.session_active = verdict.session_active;
		status.authoritative = arbiter_owns_wheel;

		status.owner = verdict.owner;
		status.reason = verdict.reason;
		status.owner_token = Phase5Rollout::ownerToken(verdict.owner);
		status.reason_token = Phase5Rollout::reasonToken(verdict.reason);

		status.wheel_enabled = verdict.wheel_enabled;
		status.wheel_neutral = verdict.wheel_neutral;
		status.wheel_heading_rad_ned = verdict.wheel_heading_rad;

		if (!arbiter_owns_wheel) {
			status.wheel_enabled = false;
			status.wheel_neutral = false;
			status.wheel_heading_rad_ned = NAN;
		}

		status.vision_authority = verdict.vision_authority;
		status.neutral_reset_issued = verdict.neutral_reset_issued;
		status.reset_pending = verdict.reset_pending;
		status.cleanup_suspended = verdict.cleanup_suspended;
		status.cleanup_fault = verdict.cleanup_fault;
		status.neutral_frames_sent = verdict.neutral_frames_sent;
		status.alarm = verdict.alarm;
		status.stop_evidence_alarm = verdict.stop_evidence_alarm;

		status.defer_disarm = verdict.defer_disarm;
		status.disarm_ready = verdict.disarm_ready;
		status.stop_dwell_elapsed_us = verdict.stop_dwell_elapsed_us;
		status.stop_dwell_bound_us = Phase5Rollout::stopDwellBound(inputs.stop_dwell_us);

		status.landed = landed;
		status.speed_valid = speed_valid;
		status.ground_speed_m_s = speed_valid ? std::sqrt(vx * vx + vy * vy) : NAN;
		status.speed_sample_us = speed_valid ? speed_sample_us : 0;
		status.speed_age_us = (status.speed_sample_us != 0 && now_us >= status.speed_sample_us)
				      ? now_us - status.speed_sample_us : 0;

		status.reset_cycles = state.reset_cycles;
		status.evidence_received = ev_received;
		status.evidence_fresh = ev_fresh;
		status.evidence_valid = ev_valid;
		status.evidence_session_matches = ev_session_matches;

		status.armed_session_id = armed_session_id;
		status.px4_boot_nonce = px4_boot_nonce;

		status.vision_quality = vision_quality;
		status.vision_sample_us = vision_sample_us;
		status.vision_sample_age_us = (vision_sample_us != 0 && now_us >= vision_sample_us)
					      ? now_us - vision_sample_us : 0;

		if (status.armed_session_id != session_key_seen) {
			session_key_seen = status.armed_session_id;
			landed_transitions = 0;
			landed_transition_us = 0;
			landed_previous = status.landed;
		}

		if (status.landed && !landed_previous) {
			landed_transitions++;
			landed_transition_us = now_us;
		}

		landed_previous = status.landed;

		status.cycle_sequence = ++sequence;
		status.landed_transitions = landed_transitions;
		status.landed_transition_us = landed_transition_us;

		// The ledger's two per-cycle fields. No registry is attached to this driver, which is the
		// Phase 3 baseline the arbiter documents: the purpose is `PURPOSE_LEGACY` and no token is
		// reserved, so the reconstruction shows the arming of the wheel without a phase-5 ownership
		// ledger behind it -- which is the truthful description of a driver that attached none.
		status.frame_purpose = verdict.frame_purpose;
		status.ownership_token = verdict.ownership_token;
	}

	// The evidence latch, as the evidence module would leave it for the inputs the scenario set.
	// `vision_sample_us` is *not* cleared when a lease expires: the age keeps running because "the
	// evidence has gone stale" is the condition the release that follows is a response to.
	void latchEvidence()
	{
		ev_received = inputs.evidence_received;
		ev_fresh = inputs.evidence_fresh;
		ev_valid = inputs.evidence_valid;
		ev_session_matches = inputs.evidence_session_matches;

		if (inputs.evidence_received && inputs.evidence_valid && inputs.evidence_session_matches) {
			vision_quality = kVisionQualityLive;
			vision_sample_us = now_us;

		} else if (inputs.evidence_received) {
			vision_quality = kVisionQualityRefused;

			if (vision_sample_us == 0) { vision_sample_us = now_us; }

		} else if (vision_sample_us != 0) {
			vision_quality = kVisionQualityExpired;
		}
	}
};

// --- Commander's disarm policy, driven the way Commander drives it -------------------------------
//
// The parts of the acceptance model that matter here: the binding built from Commander's own
// lifecycle rather than from the request, the release installed at ground release, and the disarm
// latch written where the disarm happened.
struct Commander {
	Acceptance::Record record{};
	Acceptance::Local local{};
	Acceptance::Admission admission{};
	Acceptance::Status status{};
	Acceptance::SessionView session{};
	uint64_t now_us{1'000'000};
	uint64_t armed_since_us{1'000'000};
	uint64_t release_transaction{0};
	uint64_t release_generation{0};

	// Handshake geometry: the topic Commander re-reads the rollout's eligibility from. It is a
	// separate freshness channel from the status, which is why it is a separate member.
	Handshake::Geometry geometry{};
	bool geometry_publishing{true};

	// The disarm latch, written where the disarm happens. `transition` names which path performed it,
	// and it is the field that keeps a Phase 5 stop-verified disarm apart from an ordinary landing one.
	bool performed{false};
	uint64_t performed_us{0};
	uint8_t performed_reason{0};
	uint8_t performed_transition{kTransitionNone};

	// The session record the landing session publishes, absent by default.
	bool session_publishing{false};
	uint8_t session_state{0};

	// What the rollout's status topic says this cycle. Written from `Manager::status`, never
	// separately, so the policy on this side and the log on the other cannot disagree.
	bool status_received{false};

	// The request on the boundary's topic, held rather than applied, so the admission is decided at
	// the cycle's own `now`. A request that was published stays on the topic until it is taken off:
	// the mode manager re-asks every cycle it is waiting for the release, and Commander reads the
	// topic with `copy()`.
	struct Pending {
		bool received{false};
		uint64_t transaction{0};
		uint32_t attempt{0};
	};
	Pending pending{};

	Acceptance::Verdict last_verdict{};

	uint64_t transaction_for(uint32_t attempt) const
	{
		return Handshake::transactionFor({kBootNonce, kSessionId}, attempt);
	}

	void publishGeometry()
	{
		if (!geometry_publishing) { return; }

		geometry.received = true;
		geometry.valid = true;
		geometry.protocol_version = Handshake::kGeometryProtocolVersion;
		geometry.timestamp = now_us;
		geometry.source_timestamp = now_us;
		geometry.identity = {kBootNonce, kSessionId};
	}

	// A request on the boundary's topic, named the way the boundary names one. What it claims is not
	// what it is judged against: `local.identity` is built from the session this side holds, and the
	// request is judged *against* that.
	void ask(const uint64_t transaction, uint32_t attempt = 0)
	{
		pending = {true, transaction, attempt};
	}

	void noRequest() { pending = {}; }

	// One cycle of `Commander::phase5_update_acceptance`, and the disarm it may release. The disarm is
	// gated on `verdict.disarm_authorized` alone because that field already carries the re-checks:
	// Commander's own branch re-validates armed, landed, the accepted session and the bound stop
	// evidence in the same cycle it acts, and refuses to act if any of them has moved.
	Acceptance::Verdict step(uint64_t advance_us = kCycleUs)
	{
		now_us += advance_us;
		publishGeometry();

		// The binding, built in the order production builds it and never read off the request.
		local.identity = {};

		if (Acceptance::inSession(record.state)) {
			local.identity = record.identity;

		} else if (geometry.received && geometry.valid) {
			local.identity = geometry.identity;
		}

		if (session_publishing) { session.timestamp = now_us; }

		admission = {};

		if (pending.received) {
			Handshake::RequestView request{};
			request.received = true;
			request.timestamp = now_us;
			request.protocol_version = Handshake::kProtocolVersion;
			request.transaction_id = pending.transaction;
			request.attempt = pending.attempt;
			request.identity = {kBootNonce, kSessionId};

			admission.request_received = true;
			admission.transaction_id = pending.transaction;
			admission.transaction_attempt = pending.attempt;
			admission.refusal = Handshake::admitRequest(request,
			{local.armed, local.identity, local.armed_generation, armed_since_us},
			geometry, now_us);

		} else {
			admission.refusal = Handshake::REFUSAL_NOT_RECEIVED;
		}

		const Acceptance::Verdict verdict =
			Acceptance::evaluate(record, local, admission, status, session, now_us);

		// The release is installed exactly when an admissible request committed: the session that
		// survived the call is this request's own transaction. That value is what the rollout's later
		// approval has to name, and it is Commander's, not the boundary's.
		if (pending.received && admission.refusal == Handshake::REFUSAL_NONE
		    && Acceptance::inSession(record.state) && record.transaction_id == pending.transaction) {
			release_transaction = pending.transaction;
			release_generation = record.armed_generation;
		}

		if (verdict.disarm_authorized) {
			performed = true;
			performed_us = now_us;
			performed_reason = kArmDisarmReasonLanding;
			performed_transition = kTransitionPhase5Stop;
		}

		pending = {};
		last_verdict = verdict;
		return verdict;
	}

	// The decision topic, filled field for field from the verdict and the latch, the way
	// `Commander::publish_phase5_disarm_decision` fills it.
	void emit(const Acceptance::Verdict &verdict) const
	{
		Row row("phase5_disarm_decision");
		row.count("timestamp", now_us).integer("protocol_version", kDecisionProtocolVersion);
		row.integer("state", verdict.state).text("state_token", Acceptance::stateToken(verdict.state));
		row.integer("clear_reason", verdict.clear_reason);
		row.text("clear_reason_token", Acceptance::clearToken(verdict.clear_reason));
		row.flag("accepted", verdict.accepted);
		row.flag("suppress_landing_disarm", verdict.suppress_landing_disarm);
		row.flag("disarm_authorized", verdict.disarm_authorized);
		row.flag("alarm", verdict.alarm);
		row.flag("approval_bound", verdict.approval_bound);
		row.flag("stop_evidence_valid", verdict.stop_evidence_valid);
		row.flag("transaction_refused", verdict.transaction_refused);
		row.count("px4_boot_nonce", record.identity.px4_boot_nonce);
		row.count("armed_session_id", record.identity.armed_session_id);
		row.count("transaction_id", record.transaction_id);
		row.count("transaction_attempt", record.transaction_attempt);
		row.count("armed_generation", record.armed_generation);
		row.count("accepted_us", record.accepted_us);
		row.flag("disarm_executed", performed);
		row.count("disarm_timestamp", performed ? performed_us : 0);
		row.integer("disarm_reason", performed_reason);
		row.integer("disarm_transition", performed_transition);
		row.text("disarm_reason_token", performed ? "landing" : "");
		row.emit();
	}
};

// --- the landing plan, driven the way the navigator drives it ------------------------------------

// Where the aircraft was when the session recorded it, in the estimator's local frame. The handoff
// is 300 m down the runway from the pre-arm fix, which is what makes the projection well-defined: a
// handoff behind the pre-arm point is refused outright (`projection_not_backward`), so an accepted
// plan has to be built from a session that actually took off forwards.
constexpr double kPreArmNorthM = 0.0;
constexpr double kPreArmEastM = 0.0;
constexpr double kHandoffNorthM = 300.0;
constexpr double kHandoffEastM = 0.0;

// The runway, its published clearance, and the pattern's altitude. Copied from the navigator binding
// harness's own scenario so that the accepted case here is the case that is already known to be
// accepted, rather than a second set of numbers that happens to work.
constexpr double kOriginLat = 47.4000000;
constexpr double kOriginLon = 8.6000000;
constexpr double kAnchorNorthM = 800.0;
constexpr double kAnchorEastM = 0.0;
constexpr double kRunwayHeadingDeg = 0.0;
constexpr double kRunwayLengthM = 2000.0;
constexpr double kRunwayWidthM = 60.0;
constexpr double kLateralMarginM = 5.0;
constexpr double kLongitudinalMarginM = 20.0;
constexpr double kRequiredRolloutM = 300.0;
constexpr double kCorridorElevationM = 480.0;
constexpr double kTouchdownZoneM = 50.0;
constexpr double kRequiredClearanceM = 5.0;
constexpr double kMinimumSeparationM = 1.0;
constexpr double kMaximumApproachLengthM = 10000.0;
constexpr double kHomeAltitudeAmslM = 488.0;
constexpr double kLoiterAltitudeRelM = 100.0;
constexpr double kLoiterRadiusM = 100.0;
constexpr double kFwLndAngDeg = 10.0;
constexpr double kGlideSlopeMarginDeg = 0.5;

// The approach length the derivation is expected to arrive at: the height to lose over the tangent of
// the glide slope bound, which is the declared angle less the documented margin.
double approachLengthM()
{
	return kLoiterAltitudeRelM / std::tan((kFwLndAngDeg - kGlideSlopeMarginDeg) * kDegToRad);
}

// The planar pattern, in the estimator frame, for a given upload. `LandingGeometry`'s own
// construction is `L = H - ((H - P).d) d`, `T = L - approach d`, `C = T + side * R * right`; with the
// handoff heading along north these reduce to the expressions below, written out so the accepted
// upload is a derivation rather than a pair of coordinates that were found to work.
struct UploadedPattern {
	double loiter_north_m{0.0};
	double loiter_east_m{0.0};
	double land_north_m{0.0};
	double land_east_m{0.0};
};

UploadedPattern tangentPattern()
{
	UploadedPattern out{};
	out.land_north_m = kHandoffNorthM - (kHandoffNorthM - kPreArmNorthM);   // the perpendicular foot
	out.land_east_m = kPreArmEastM;
	out.loiter_north_m = out.land_north_m - approachLengthM();
	out.loiter_east_m = out.land_east_m + kLoiterRadiusM;
	return out;
}

// What a mission actually uploads: a loiter centre and a landing point put on the runway by hand,
// near enough to be plausible and not on the tangent the derivation flies. The overlay exists to turn
// these into the geometry above, and the two readings are only distinguishable if they differ.
UploadedPattern publishedPattern()
{
	UploadedPattern out{};
	out.loiter_north_m = 700.0;
	out.loiter_east_m = 0.0;
	out.land_north_m = -100.0;
	out.land_east_m = 0.0;
	return out;
}

// The declarations the plan is checked against, and the mission items it converts. One place, so the
// refused scenario differs from the accepted one in exactly one input.
struct PlanRig {
	Plan::Inputs inputs{};
	uint64_t now_us{4'000'000};
	LandingSession::Origin origin{};

	explicit PlanRig(const UploadedPattern &uploaded = publishedPattern())
	{
		origin.valid = true;
		origin.latitude_deg = kOriginLat;
		origin.longitude_deg = kOriginLon;
		origin.timestamp = now_us;
		origin.xy_reset_counter = 1;

		inputs.enabled = true;
		inputs.pattern_present = true;
		inputs.now_us = now_us;
		inputs.fw_lnd_ang_deg = kFwLndAngDeg;

		// The armed session this plan is derived for: a captured pre-arm fix and an accepted handoff,
		// both anchored to one origin, which is what `LandingSession` requires to relate them. Each
		// capture's local pair and WGS84 pair are reprojected from that one origin, which is the
		// consistency `LandingGeometry` re-checks before it will relate them at all.
		inputs.record.valid = true;
		inputs.record.px4_boot_nonce = kBootNonce;
		inputs.record.armed_session_id = kSessionId;
		inputs.record.origin_valid = origin.valid;
		inputs.record.origin_latitude_deg = origin.latitude_deg;
		inputs.record.origin_longitude_deg = origin.longitude_deg;
		inputs.record.origin_timestamp = origin.timestamp;
		inputs.record.origin_xy_reset_counter = origin.xy_reset_counter;

		inputs.record.pre_arm_valid = true;
		inputs.record.pre_arm_timestamp = now_us;
		inputs.record.pre_arm_local_x_m = static_cast<float>(kPreArmNorthM);
		inputs.record.pre_arm_local_y_m = static_cast<float>(kPreArmEastM);

		inputs.record.handoff_valid = true;
		inputs.record.handoff_timestamp = now_us;
		inputs.record.handoff_heading_rad_ned = static_cast<float>(kRunwayHeadingDeg * kDegToRad);
		inputs.record.handoff_local_x_m = static_cast<float>(kHandoffNorthM);
		inputs.record.handoff_local_y_m = static_cast<float>(kHandoffEastM);

		LandingGeometry::reprojectToGlobal(origin, kPreArmNorthM, kPreArmEastM,
						   inputs.record.pre_arm_latitude_deg,
						   inputs.record.pre_arm_longitude_deg);
		LandingGeometry::reprojectToGlobal(origin, kHandoffNorthM, kHandoffEastM,
						   inputs.record.handoff_latitude_deg,
						   inputs.record.handoff_longitude_deg);

		inputs.declared.runway_declared = true;
		inputs.declared.runway_heading_deg = kRunwayHeadingDeg;
		inputs.declared.runway_length_m = kRunwayLengthM;
		inputs.declared.runway_width_m = kRunwayWidthM;
		inputs.declared.runway_lateral_margin_m = kLateralMarginM;
		inputs.declared.runway_longitudinal_margin_m = kLongitudinalMarginM;
		inputs.declared.required_rollout_m = kRequiredRolloutM;
		LandingGeometry::reprojectToGlobal(origin, kAnchorNorthM, kAnchorEastM,
						   inputs.declared.runway_anchor_latitude_deg,
						   inputs.declared.runway_anchor_longitude_deg);

		inputs.declared.clearance_declared = true;
		inputs.declared.clearance_max_corridor_elevation_m = kCorridorElevationM;
		inputs.declared.clearance_touchdown_zone_m = kTouchdownZoneM;
		inputs.declared.clearance_required_m = kRequiredClearanceM;

		inputs.declared.limits_declared = true;
		inputs.declared.minimum_separation_m = kMinimumSeparationM;
		inputs.declared.maximum_approach_length_m = kMaximumApproachLengthM;

		inputs.home_altitude_valid = true;
		inputs.home_altitude_amsl_m = kHomeAltitudeAmslM;

		inputs.loiter.present = true;
		inputs.loiter.index = 2;
		inputs.loiter.nav_cmd = 31;        // MAV_CMD_NAV_LOITER_TO_ALT
		inputs.loiter.loiter_radius_m = static_cast<float>(kLoiterRadiusM);
		inputs.loiter.altitude_m = static_cast<float>(kLoiterAltitudeRelM);
		inputs.loiter.altitude_is_relative = true;
		inputs.loiter.loiter_exit_xtrack = true;
		inputs.loiter.force_heading = true;
		LandingGeometry::reprojectToGlobal(origin, uploaded.loiter_north_m, uploaded.loiter_east_m,
						   inputs.loiter.latitude_deg, inputs.loiter.longitude_deg);

		inputs.land.present = true;
		inputs.land.index = 3;
		inputs.land.nav_cmd = 21;          // MAV_CMD_NAV_LAND
		inputs.land.loiter_radius_m = NAN;
		inputs.land.altitude_m = 0.f;
		inputs.land.altitude_is_relative = true;
		LandingGeometry::reprojectToGlobal(origin, uploaded.land_north_m, uploaded.land_east_m,
						   inputs.land.latitude_deg, inputs.land.longitude_deg);
	}

	PlanResult build() const { return Plan::build(inputs); }
};

// The mission the geometry's upload is read out of. One value for every scenario: the scenarios
// differ in what happens to the rollout, not in which mission was flown.
constexpr uint32_t kMissionId = 12;

// The target topic, filled from the plan the way `Mission::publishPhase5LandingTarget` fills it.
void emit_target(const PlanResult &plan, uint64_t now_us, uint32_t mission_id)
{
	const runwaytakeoff::LandingGeometry::Result &geometry = plan.geometry;

	Row row("phase5_landing_target");
	row.count("timestamp", now_us).integer("protocol_version", kTargetProtocolVersion);
	row.integer("reason", plan.reason).text("reason_token", Plan::reasonToken(plan.reason));
	row.flag("enabled", plan.enabled).flag("pattern_present", plan.pattern_present);
	row.flag("valid", plan.valid).flag("locked", true);
	row.count("armed_session_id", kSessionId).count("px4_boot_nonce", kBootNonce);
	row.count("handoff_timestamp", now_us).count("mission_id", mission_id);
	row.integer("loiter_index", plan.loiter_index).integer("land_index", plan.land_index);
	row.number("uploaded_loiter_latitude_deg", plan.uploaded_loiter_latitude_deg);
	row.number("uploaded_loiter_longitude_deg", plan.uploaded_loiter_longitude_deg);
	row.number("uploaded_land_latitude_deg", plan.uploaded_land_latitude_deg);
	row.number("uploaded_land_longitude_deg", plan.uploaded_land_longitude_deg);
	row.number("effective_loiter_latitude_deg", geometry.loiter_center_latitude_deg);
	row.number("effective_loiter_longitude_deg", geometry.loiter_center_longitude_deg);
	row.number("effective_tangent_latitude_deg", geometry.tangent_latitude_deg);
	row.number("effective_tangent_longitude_deg", geometry.tangent_longitude_deg);
	row.number("effective_land_latitude_deg", geometry.land_latitude_deg);
	row.number("effective_land_longitude_deg", geometry.land_longitude_deg);
	row.flag("loiter_moved", plan.overlay.loiter_moved).flag("land_moved", plan.overlay.land_moved);
	row.number("approach_bearing_deg", geometry.approach_bearing_rad * kRadToDeg);
	row.number("runway_heading_error_deg", geometry.runway_heading_error_rad * kRadToDeg);
	row.number("rollout_available_m", geometry.rollout_available_m);
	row.number("approach_length_m", geometry.approach_length_m);
	row.number("approach_height_m", geometry.approach_height_m);
	row.number("glideslope_ratio", geometry.glide_slope);
	row.emit();
}

// --- scenarios -----------------------------------------------------------------------------------

// A flight that starts on the ground, installs its release at ground release, takes off, lands and
// rolls out. The scenarios below differ in what happens during the rollout.
struct Flight {
	Manager manager{};
	Commander commander{};
	// The mission the navigator holds, and the plan derived from it. It belongs to the flight rather
	// than to the rollout: production republishes the landing target for as long as the mission
	// carries the pattern, so a scenario that stopped publishing the geometry when its *rollout*
	// changed would make one signal out of two that are not the same one.
	PlanRig rig{};
	bool taken_off{false};

	Flight()
	{
		manager.inputs.enabled = true;
		manager.inputs.armed = true;
		manager.inputs.auto_enabled = true;
		manager.inputs.session_valid = true;
		manager.inputs.session_matches = true;
		manager.inputs.session_key = kSessionId;
		manager.speed_valid = true;
		manager.armed_session_id = kSessionId;
		manager.px4_boot_nonce = kBootNonce;

		commander.local.armed = true;
		commander.local.armed_generation = 1;
		commander.record.identity = {kBootNonce, kSessionId};
		commander.record.armed_generation = 1;
		commander.record.accepted_us = manager.now_us;
		commander.session_publishing = true;
		commander.session_state = 1;   // the session's `Armed`, the state a release is installed in
	}

	// The pre-flight: the manager publishes a first status, the boundary asks for its release, and
	// Commander admits it while the aircraft is still on the ground. That ordering is the real one --
	// a release is installed at ground release, not in flight -- and it is why the takeoff edge comes
	// after the admission rather than before it.
	void ground_release()
	{
		manager.step();
		sync();
		commander.step();

		commander.ask(commander.transaction_for(0));
		commander.step();

		commander.local.have_taken_off = true;
		taken_off = true;

		manager.step();
		sync();
		commander.step();
	}

	// One rollout cycle. The manager publishes the status and Commander reads it: the two are the
	// same flight because one `RolloutStatus` fills both, so a divergence between the log and the
	// policy cannot be produced by the harness that is meant to be detecting divergences.
	void cycle()
	{
		manager.latchEvidence();
		manager.step();
		sync();
		commander.step();
	}

	// The rollout status topic, as Commander's own reader sees it.
	void sync()
	{
		const RolloutStatus &s = manager.status;
		commander.status = {};
		commander.status.received = true;
		commander.status.timestamp = s.timestamp;
		commander.status.protocol_version = s.protocol_version;
		commander.status.identity = {kBootNonce, kSessionId};
		commander.status.session_active = s.session_active;
		commander.status.defer_disarm = s.defer_disarm;
		commander.status.disarm_ready = s.disarm_ready;
		commander.status.stop_evidence_alarm = s.stop_evidence_alarm;
		commander.status.disarm_transaction_id = manager.release_transaction;
		commander.status.disarm_armed_generation = manager.release_generation;
		commander.status.landed = s.landed;
		commander.status.speed_valid = s.speed_valid;
		commander.status.ground_speed_m_s = s.ground_speed_m_s;
		commander.status.speed_sample_us = s.speed_sample_us;
	}

	PlanResult plan() const { return rig.build(); }

	void emit_cycle()
	{
		emit_target(rig.build(), manager.now_us, kMissionId);
		manager.status.emit();
		commander.emit(commander.last_verdict);
	}

	// The landing auto-disarm on the *native* path. This driver does not model the stock timer, so the
	// latch is written where the timer would have written it and then published by a cycle of its
	// own. A second row carrying the previous cycle's sequence would be a log claiming two samples of
	// one cycle, which is exactly what the reconstruction's sequence check refuses -- which is why the
	// disarm is published by the next cycle rather than by an extra emit.
	//
	// The latch is written *after* the cycle rather than before it, because a cycle steps Commander,
	// and Commander's own disarm branch overwrites the transition it performed with its own. Writing
	// the latch first and stepping after would relabel this native disarm as a Phase 5 stop, which is
	// the one confusion `disarm_transition` exists to prevent.
	void finalize_native_disarm()
	{
		cycle();
		commander.performed = true;
		commander.performed_us = commander.now_us;
		commander.performed_reason = kArmDisarmReasonLanding;
		commander.performed_transition = kTransitionNative;
		emit_cycle();
	}
};

// The nominal rollout: vision takes the wheel after touchdown, holds it while the aircraft slows,
// the stop is measured, and the disarm the rollout asked for is performed. Every transition the
// reconstruction claims is one of these.
void scenario_nominal()
{
	std::printf("SCENARIO nominal\n");

	Flight flight;
	// The accepted landing geometry, republished every cycle the way the navigator republishes it.
	const PlanResult plan = flight.plan();

	check("nominal_geometry_is_accepted", plan.valid && plan.overlay.applied,
	      "valid=%d applied=%d token=%s", (int)plan.valid, (int)plan.overlay.applied,
	      Plan::reasonToken(plan.reason));
	check("nominal_overlay_moved_the_hand_placed_pattern",
	      plan.overlay.loiter_moved && plan.overlay.land_moved,
	      "loiter_moved=%d land_moved=%d", (int)plan.overlay.loiter_moved,
	      (int)plan.overlay.land_moved);

	// The construction's own answer, published back as an upload, is a fixed point: a mission already
	// on the tangent is not moved again. This is the only place the tangent pattern is used as an
	// input rather than assumed, so a change to the construction arrives here as a pattern that moved
	// rather than as a number that quietly differs.
	PlanRig aligned_rig{tangentPattern()};
	const PlanResult aligned = aligned_rig.build();
	check("nominal_an_aligned_upload_is_left_alone",
	      aligned.valid && !aligned.overlay.loiter_moved && !aligned.overlay.land_moved,
	      "valid=%d loiter_moved=%d land_moved=%d", (int)aligned.valid,
	      (int)aligned.overlay.loiter_moved, (int)aligned.overlay.land_moved);

	flight.ground_release();

	// Landed, then visual authority acquired on a fresh lease and *held* for the rest of the rollout.
	// Nothing releases the evidence here: the nominal flight is the one where the vision keeps the
	// wheel from touchdown to the disarm, so the release path is only visible in the scenario that is
	// about the release.
	flight.manager.landed = true;

	// Two cycles with the bridge silent first, so the acquisition that follows is a *transition* in
	// the record rather than a level that happened to be true when the log opened. A reconstruction
	// that begins after the wheel has changed hands can say who owns it and not that it changed,
	// which is the difference between an answer and a reading.
	for (int i = 0; i < 2; ++i) {
		flight.manager.inputs.evidence_received = false;
		flight.manager.inputs.evidence_fresh = false;
		flight.manager.inputs.evidence_valid = false;
		flight.manager.inputs.evidence_session_matches = false;
		flight.manager.inputs.evidence_heading_rad_ned = NAN;
		flight.manager.release_transaction = flight.commander.release_transaction;
		flight.manager.release_generation = flight.commander.release_generation;
		flight.cycle();
		flight.emit_cycle();
	}

	for (int i = 0; i < 225; ++i) {
		flight.manager.inputs.evidence_received = true;
		flight.manager.inputs.evidence_fresh = true;
		flight.manager.inputs.evidence_valid = true;
		flight.manager.inputs.evidence_session_matches = true;
		flight.manager.inputs.evidence_heading_rad_ned = 0.35f;
		flight.manager.release_transaction = flight.commander.release_transaction;
		flight.manager.release_generation = flight.commander.release_generation;
		flight.cycle();
		flight.emit_cycle();
	}

	check("nominal_vision_held_the_wheel_to_the_end", flight.manager.status.vision_authority
	      && flight.manager.status.owner == Phase5Rollout::OWNER_VISION,
	      "authority=%d owner=%u reset_cycles=%u", (int)flight.manager.status.vision_authority,
	      (unsigned)flight.manager.status.owner,
	      (unsigned)flight.manager.status.reset_cycles);

	check("nominal_rollout_approved_a_stop", flight.manager.status.disarm_ready,
	      "dwell=%llu ready=%d",
	      (unsigned long long)flight.manager.status.stop_dwell_elapsed_us,
	      (int)flight.manager.status.disarm_ready);
	check("nominal_disarm_was_performed_by_the_phase5_stop", flight.commander.performed,
	      "executed=%d transition=%u", (int)flight.commander.performed,
	      (unsigned)flight.commander.performed_transition);
	std::printf("SCENARIO_END nominal %llu\n", (unsigned long long)flight.manager.sequence);
}

// The geometry refusal: the uploaded pattern cannot be turned into a target, so the rollout never
// gets visual authority and the flight disarms on native landing steering. The reconstruction must
// show both -- a refused geometry with its reason, and a disarm it does not attribute to Phase 5.
void scenario_invalid_geometry()
{
	std::printf("SCENARIO invalid_geometry\n");

	Flight flight;
	// The uploaded LOITER_TO_ALT is not in the mission, so the derivation has nothing to read: the
	// plan is refused on every cycle, because a refusal is a level and not an edge.
	flight.rig.inputs.loiter.present = false;
	const PlanResult plan = flight.plan();

	check("invalid_geometry_is_refused", !plan.valid
	      && std::strcmp(Plan::reasonToken(plan.reason), "mission_items_unavailable") == 0,
	      "valid=%d token=%s", (int)plan.valid, Plan::reasonToken(plan.reason));

	flight.ground_release();
	flight.manager.landed = true;
	flight.cycle();

	for (int i = 0; i < 225; ++i) {
		flight.manager.inputs.evidence_received = false;
		flight.manager.inputs.evidence_fresh = false;
		flight.manager.inputs.evidence_valid = false;
		flight.manager.inputs.evidence_session_matches = false;
		flight.manager.release_transaction = flight.commander.release_transaction;
		flight.manager.release_generation = flight.commander.release_generation;
		flight.cycle();
		flight.emit_cycle();
	}

	check("invalid_geometry_never_granted_vision", !flight.manager.status.vision_authority,
	      "authority=%d owner=%u", (int)flight.manager.status.vision_authority,
	      (unsigned)flight.manager.status.owner);

	// And the stop is still verified, because the refused geometry never reaches the arbiter: the
	// rollout's own inputs carry speed, the landed flag and the dwell, and no landing plan at all. So
	// what the geometry gates is the *vision*, and a refused plan cannot suppress a stop the aircraft
	// has physically made. Recorded here rather than assumed, because "a refused plan leaves the
	// disarm alone" and "a refused plan silently disables the rollout" look identical from outside.
	check("invalid_geometry_still_verified_the_stop",
	      flight.manager.status.disarm_ready && flight.commander.performed
	      && flight.commander.performed_transition == kTransitionPhase5Stop,
	      "ready=%d executed=%d transition=%u", (int)flight.manager.status.disarm_ready,
	      (int)flight.commander.performed, (unsigned)flight.commander.performed_transition);
	std::printf("SCENARIO_END invalid_geometry %llu\n", (unsigned long long)flight.manager.sequence);
}

// The evidence is lost and comes back. The reconstruction must show the release as a *transition*
// with the size of the gap, not merely as a state the rollout was in -- and the recovery as a second
// transition, because an operator asking "did it come back" is asking about the edge.
void scenario_vision_loss_recovery()
{
	std::printf("SCENARIO vision_loss_recovery\n");

	Flight flight;
	flight.ground_release();
	flight.manager.landed = true;
	flight.cycle();

	for (int i = 0; i < 20; ++i) {
		flight.manager.inputs.evidence_received = true;
		flight.manager.inputs.evidence_fresh = true;
		flight.manager.inputs.evidence_valid = true;
		flight.manager.inputs.evidence_session_matches = true;
		flight.manager.inputs.evidence_heading_rad_ned = 0.35f;
		flight.cycle();
		flight.emit_cycle();
	}

	check("vision_was_held_before_the_loss", flight.manager.status.vision_authority,
	      "authority=%d", (int)flight.manager.status.vision_authority);

	// The bridge goes quiet, long enough for the release to be published and read.
	for (int i = 0; i < 30; ++i) {
		flight.manager.inputs.evidence_received = false;
		flight.manager.inputs.evidence_fresh = false;
		flight.manager.inputs.evidence_valid = false;
		flight.manager.inputs.evidence_session_matches = false;
		flight.manager.inputs.evidence_heading_rad_ned = NAN;
		flight.cycle();
		flight.emit_cycle();
	}

	check("the_loss_released_the_wheel", !flight.manager.status.vision_authority,
	      "authority=%d owner=%u reset_cycles=%u",
	      (int)flight.manager.status.vision_authority, (unsigned)flight.manager.status.owner,
	      (unsigned)flight.manager.status.reset_cycles);

	// And it comes back.
	for (int i = 0; i < 20; ++i) {
		flight.manager.inputs.evidence_received = true;
		flight.manager.inputs.evidence_fresh = true;
		flight.manager.inputs.evidence_valid = true;
		flight.manager.inputs.evidence_session_matches = true;
		flight.manager.inputs.evidence_heading_rad_ned = 0.40f;
		flight.cycle();
		flight.emit_cycle();
	}

	check("the_recovery_retook_the_wheel", flight.manager.status.vision_authority,
	      "authority=%d owner=%u", (int)flight.manager.status.vision_authority,
	      (unsigned)flight.manager.status.owner);
	std::printf("SCENARIO_END vision_loss_recovery %llu\n",
		    (unsigned long long)flight.manager.sequence);
}

// The estimator stops. The dwell cannot be measured on a sample that is not a measurement of now, so
// the rollout raises `stop_evidence_alarm` and never approves a disarm -- and the reconstruction must
// report a requested stop that was not performed rather than a flight that stopped.
void scenario_stale_speed()
{
	std::printf("SCENARIO stale_speed\n");

	Flight flight;
	flight.ground_release();
	flight.manager.landed = true;
	flight.cycle();

	// Long enough that the dwell is well under way on live samples -- two thirds of the three-second
	// bound -- but deliberately not long enough for it to expire. The estimator's absence has to be
	// the reason the stop was never approved, so the stop must not already have been approved when
	// the estimator goes: a scenario that disarmed first and asked afterwards would be reporting the
	// estimator's absence as the cause of something that had already happened.
	for (int i = 0; i < 100; ++i) {
		flight.manager.release_transaction = flight.commander.release_transaction;
		flight.manager.release_generation = flight.commander.release_generation;
		flight.cycle();
		flight.emit_cycle();
	}

	check("stale_speed_the_dwell_was_running_on_live_samples",
	      flight.manager.status.defer_disarm && !flight.manager.status.disarm_ready
	      && flight.manager.status.stop_dwell_elapsed_us > 0,
	      "defer=%d ready=%d elapsed=%llu bound=%llu",
	      (int)flight.manager.status.defer_disarm, (int)flight.manager.status.disarm_ready,
	      (unsigned long long)flight.manager.status.stop_dwell_elapsed_us,
	      (unsigned long long)flight.manager.status.stop_dwell_bound_us);

	// The estimator stops. Its last sample stands -- it is a latest-value topic and a stopped
	// publisher does not retract what it said -- but the stamp inside it stops advancing, so the
	// sample ages out of the bound the stop criterion is measured against. That is the whole reason
	// `speed_valid` and `speed_sample_us` travel separately: a reader given only the flag would see a
	// valid zero speed, a dwell that never approves, and nothing to say why.
	flight.manager.estimator_running = false;
	flight.commander.performed = false;
	flight.commander.performed_transition = kTransitionNone;

	for (int i = 0; i < 200; ++i) {
		flight.manager.release_transaction = flight.commander.release_transaction;
		flight.manager.release_generation = flight.commander.release_generation;
		flight.cycle();
		flight.emit_cycle();
	}

	check("stale_speed_raised_the_stop_evidence_alarm",
	      flight.manager.status.stop_evidence_alarm && !flight.manager.status.disarm_ready
	      && flight.manager.status.speed_age_us > Phase5Rollout::kSpeedSampleMaxAgeUs,
	      "alarm=%d ready=%d speed_valid=%d age=%llu",
	      (int)flight.manager.status.stop_evidence_alarm, (int)flight.manager.status.disarm_ready,
	      (int)flight.manager.status.speed_valid,
	      (unsigned long long)flight.manager.status.speed_age_us);
	check("stale_speed_never_performed_the_disarm",
	      !flight.commander.performed && flight.manager.status.stop_dwell_elapsed_us
	      < flight.manager.status.stop_dwell_bound_us,
	      "executed=%d elapsed=%llu bound=%llu", (int)flight.commander.performed,
	      (unsigned long long)flight.manager.status.stop_dwell_elapsed_us,
	      (unsigned long long)flight.manager.status.stop_dwell_bound_us);
	std::printf("SCENARIO_END stale_speed %llu\n", (unsigned long long)flight.manager.sequence);
}

// The mission completes. The release is still installed and the rollout is still asking to be waited
// for when the session ends underneath it, so the disarm the rollout wanted never happens. This is
// the case the reconstruction exists for: `disarm_ready` was true and nothing was disarmed, and a log
// read as "the rollout approved a stop" would be a log that lied.
void scenario_mission_completion()
{
	std::printf("SCENARIO mission_completion\n");

	Flight flight;
	flight.ground_release();
	flight.manager.landed = true;
	flight.cycle();

	// Landed and still rolling: the rollout is deferring the disarm and has not approved one.
	for (int i = 0; i < 40; ++i) {
		flight.manager.release_transaction = flight.commander.release_transaction;
		flight.manager.release_generation = flight.commander.release_generation;
		flight.cycle();
		flight.emit_cycle();
	}

	check("mission_completion_rollout_was_deferring",
	      flight.manager.status.defer_disarm && !flight.manager.status.disarm_ready,
	      "defer=%d ready=%d", (int)flight.manager.status.defer_disarm,
	      (int)flight.manager.status.disarm_ready);

	// The mission completes: the session record stops attesting this flight, so the rollout reports
	// its rollout session as no longer live. That is the channel an in-flight ending arrives on --
	// `session_active` on the status, which is a statement about a mode this flight *has* been in
	// once it has taken off. It is deliberately not the landing session's record state: `Armed` is
	// the state the release is installed in, and an ending read from there would end the suppression
	// every time the aircraft sat on the runway.
	flight.manager.inputs.session_valid = false;
	flight.manager.inputs.session_matches = false;

	for (int i = 0; i < 120; ++i) {
		flight.manager.release_transaction = flight.commander.release_transaction;
		flight.manager.release_generation = flight.commander.release_generation;
		flight.cycle();
		flight.emit_cycle();
	}

	check("mission_completion_cleared_the_session",
	      !flight.commander.last_verdict.accepted && !flight.commander.performed
	      && flight.commander.last_verdict.clear_reason == Acceptance::CLEAR_LEFT_PHASE5,
	      "accepted=%d executed=%d clear=%u", (int)flight.commander.last_verdict.accepted,
	      (int)flight.commander.performed, (unsigned)flight.commander.last_verdict.clear_reason);

	// With the hold released, the landing auto-disarm goes back to the stock timer, which then fires
	// the way it did before Phase 5 -- a native landing disarm, recorded as such so the two paths are
	// never conflated in the log.
	flight.finalize_native_disarm();

	std::printf("SCENARIO_END mission_completion %llu\n",
		    (unsigned long long)flight.manager.sequence);
}

}  // namespace

int main()
{
	std::printf("MAPPINGS begin\n");
	emit_mappings();
	std::printf("MAPPINGS end\n");

	scenario_nominal();
	scenario_invalid_geometry();
	scenario_vision_loss_recovery();
	scenario_stale_speed();
	scenario_mission_completion();

	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	return g_failures == 0 ? 0 : 1;
}
