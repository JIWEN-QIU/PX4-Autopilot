/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Host harness for the Phase 5 landing-session record.
 *
 * `phase5_session_record_snapshot_test.py` compiles this file together with the production
 * `runway_takeoff/LandingSession.cpp` and runs the resulting binary. The harness therefore
 * exercises the real capture, rejection, invalidation and reprojection policy rather than
 * asserting against its source text.
 *
 * It deliberately does not reimplement the record. Each observation below is a property of the
 * production type, and the reprojection is checked against an independently written great-circle
 * distance and initial-bearing computation rather than against a copy of the projection itself.
 *
 * Output: one `CHECK <name> PASS` or `CHECK <name> FAIL <detail>` line per observation, then
 * `SUMMARY checks=<n> failures=<n>`. Exit status is 1 if any observation failed.
 *
 ****************************************************************************/

#include "LandingSession.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace
{

using runwaytakeoff::LandingSession;

int g_failures = 0;
std::vector<std::string> g_names;

void check(const std::string &name, const bool ok, const std::string &detail = "")
{
	g_names.push_back(name);

	if (ok) {
		std::printf("CHECK %s PASS\n", name.c_str());

	} else {
		++g_failures;
		std::printf("CHECK %s FAIL %s\n", name.c_str(), detail.c_str());
	}
}

void checkEqual(const std::string &name, const uint64_t actual, const uint64_t expected)
{
	char detail[128];
	std::snprintf(detail, sizeof(detail), "actual=%llu expected=%llu",
		      static_cast<unsigned long long>(actual), static_cast<unsigned long long>(expected));
	check(name, actual == expected, detail);
}

void checkNear(const std::string &name, const double actual, const double expected, const double tolerance)
{
	char detail[160];
	std::snprintf(detail, sizeof(detail), "actual=%.9g expected=%.9g tolerance=%.3g", actual, expected, tolerance);
	check(name, std::isfinite(actual) && std::fabs(actual - expected) <= tolerance, detail);
}

constexpr double kPi = 3.14159265358979323846;

double radians(const double degrees) { return degrees * (kPi / 180.0); }

// Azimuthal-equidistant reference radius, used only by these independent checks.
constexpr double kEarthRadius = 6371000.0;

// ---------------------------------------------------------------------------------------------
// Independent reference: great-circle distance and initial bearing. Written from the standard
// spherical formulae, not derived from LandingSession::projectToLocal.
// ---------------------------------------------------------------------------------------------

double greatCircleDistance(const double lat1_deg, const double lon1_deg, const double lat2_deg, const double lon2_deg)
{
	const double lat1 = radians(lat1_deg);
	const double lat2 = radians(lat2_deg);
	const double d_lat = lat2 - lat1;
	const double d_lon = radians(lon2_deg - lon1_deg);
	const double h = std::sin(d_lat / 2.0) * std::sin(d_lat / 2.0)
			 + std::cos(lat1) * std::cos(lat2) * std::sin(d_lon / 2.0) * std::sin(d_lon / 2.0);
	return 2.0 * kEarthRadius * std::asin(std::min(1.0, std::sqrt(h)));
}

double initialBearing(const double lat1_deg, const double lon1_deg, const double lat2_deg, const double lon2_deg)
{
	const double lat1 = radians(lat1_deg);
	const double lat2 = radians(lat2_deg);
	const double d_lon = radians(lon2_deg - lon1_deg);
	return std::atan2(std::sin(d_lon) * std::cos(lat2),
			  std::cos(lat1) * std::sin(lat2) - std::sin(lat1) * std::cos(lat2) * std::cos(d_lon));
}

// ---------------------------------------------------------------------------------------------
// Fixture values.
// ---------------------------------------------------------------------------------------------

// PX4-owned boot identity, as published by GroundAlignment on `ground_alignment_status`.
constexpr uint64_t kBootNonce = 0x0f0e0d0c0b0a0908ULL;
constexpr uint64_t kSecondBootNonce = 0x1112131415161718ULL;

// The estimator local origin. In SITL this is also where PX4 Home sits, which is exactly why the
// recorded capture must never be this point.
constexpr double kOriginLat = 47.397742;
constexpr double kOriginLon = 8.545594;

// The QGC planned home position, deliberately distinct from both the origin and the estimate.
constexpr double kPlannedHomeLat = 47.399111;
constexpr double kPlannedHomeLon = 8.549222;

// An early disarmed estimate, and the newest one observed while disarmed. The newest is what the
// Arm transition must freeze.
constexpr double kEarlyLat = 47.397500;
constexpr double kEarlyLon = 8.545100;
constexpr float kEarlyX = 12.0f;
constexpr float kEarlyY = -3.5f;

constexpr double kPreArmLat = 47.397600;
constexpr double kPreArmLon = 8.545200;
constexpr float kPreArmX = 15.5f;
constexpr float kPreArmY = -4.25f;

// The estimate presented *on* the Arm cycle. It is deliberately its own distinct position, because
// the arm command and the estimator publish interleave: this sample may have been produced after
// the arming edge, so it is not a legal pre-Arm capture and the record must never freeze it.
constexpr double kArmCycleLat = 47.397650;
constexpr double kArmCycleLon = 8.545260;
constexpr float kArmCycleX = 16.25f;
constexpr float kArmCycleY = -4.5f;

// The estimate at the accepted Phase 3 handoff, plus the accepted heading.
constexpr double kHandoffLat = 47.398100;
constexpr double kHandoffLon = 8.545900;
constexpr float kHandoffX = 42.0f;
constexpr float kHandoffY = 6.75f;
constexpr float kHandoffHeadingRad = 0.7853981f; // 45 deg
constexpr uint64_t kHandoffSenderSession = 0xa1a2a3a4a5a6a7a8ULL;
constexpr uint64_t kHandoffSequence = 17;

// The estimate on the cycle *after* the acceptance. The owner only observes the accepted handoff
// then, by which time the vehicle has run on down the runway. The record must record the handoff
// position, not this one.
constexpr double kMovedLat = 47.398400;
constexpr double kMovedLon = 8.546300;
constexpr float kMovedX = 47.0f;
constexpr float kMovedY = 8.5f;

constexpr uint64_t kT0 = 20'000'000;      // [us] an arbitrary cycle time
constexpr uint64_t kTtl = LandingSession::kSampleTtlUs;

LandingSession::Origin makeOrigin(const double lat = kOriginLat, const double lon = kOriginLon,
				  const uint64_t timestamp = 1'000, const uint32_t counter = 0)
{
	LandingSession::Origin origin{};
	origin.valid = true;
	origin.latitude_deg = lat;
	origin.longitude_deg = lon;
	origin.timestamp = timestamp;
	origin.xy_reset_counter = counter;
	return origin;
}

LandingSession::Sample makeSample(const double lat, const double lon, const float x, const float y,
				  const uint64_t timestamp, const LandingSession::Origin &reference)
{
	LandingSession::Sample sample{};
	sample.valid = true;
	sample.timestamp = timestamp;
	sample.latitude_deg = lat;
	sample.longitude_deg = lon;
	sample.local_x_m = x;
	sample.local_y_m = y;
	sample.origin = reference;
	return sample;
}

// One vehicle: a record plus the plain inputs its owner feeds it. The owner evaluates the record
// once per cycle, and the cycle is identified by `now` — the same value it stamps into a handoff
// claim, exactly as `FixedWingModeManager` passes one `now` to both.
struct Vehicle {
	LandingSession session{};
	LandingSession::Origin reference{makeOrigin()};
	uint64_t now{kT0};
	uint64_t boot_nonce{kBootNonce};

	// The cycle in which the Phase 3 handoff was accepted. The record only ever learns of the
	// acceptance on the following cycle, so this is not the cycle that observes it.
	uint64_t accepted_cycle{0};

	LandingSession::Sample observed(const double lat, const double lon, const float x, const float y,
					const uint64_t timestamp = 0) const
	{
		return makeSample(lat, lon, x, y, timestamp == 0 ? now : timestamp, reference);
	}

	LandingSession::Sample handoffEstimate(const uint64_t timestamp) const
	{
		return observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY, timestamp);
	}

	LandingSession::Sample movedEstimate(const uint64_t timestamp) const
	{
		return observed(kMovedLat, kMovedLon, kMovedX, kMovedY, timestamp);
	}

	// The estimate the estimator happens to be publishing on the cycle that detects the Arm edge.
	LandingSession::Sample armCycleEstimate() const
	{
		return observed(kArmCycleLat, kArmCycleLon, kArmCycleX, kArmCycleY);
	}

	void disconnect() { session.update(now, false, false, false, boot_nonce, observed(kEarlyLat, kEarlyLon,
				  kEarlyX, kEarlyY)); }

	// The Arm transition. It presents an estimate of its own, which must never be the capture.
	void arm(const bool chain_ok = true)
	{
		session.update(now, true, chain_ok, false, boot_nonce, armCycleEstimate());
	}

	void armedCycle(const LandingSession::Sample &sample, const bool chain_ok = true,
			const bool manual_abort = false)
	{
		session.update(now, true, chain_ok, manual_abort, boot_nonce, sample);
	}

	// The cycle that accepts the Phase 3 handoff, as GroundAlignment does: it stamps the accepted
	// handoff with this cycle's `now`.
	void acceptHandoffCycle()
	{
		armedCycle(handoffEstimate(now));
		accepted_cycle = now;
	}

	LandingSession::Handoff handoffClaim(const uint64_t accepted) const
	{
		LandingSession::Handoff handoff{};
		handoff.valid = true;
		handoff.accepted_cycle = accepted;
		handoff.px4_boot_nonce = boot_nonce;
		handoff.sender_session_id = kHandoffSenderSession;
		handoff.sequence = kHandoffSequence;
		handoff.heading_rad_ned = kHandoffHeadingRad;
		return handoff;
	}

	// Everything an approved handoff needs, stopping on the cycle that observes the acceptance with
	// the vehicle already moved on. Nothing is latched, so a fixture can present its own claim.
	void armAndAcceptHandoff()
	{
		now = kT0 - 1'000'000;
		disconnect();                                 // estimate observed while disarmed
		now = kT0 - 300'000;
		session.update(now, false, false, false, boot_nonce,
			       observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));
		now = kT0;
		arm();                                        // Arm transition freezes the pre-Arm capture
		now = kT0 + 3'000'000;
		acceptHandoffCycle();                         // the cycle that accepts the handoff
		now = kT0 + 3'020'000;                        // the cycle that observes the acceptance
		armedCycle(movedEstimate(now));
	}

	// The full approved sequence, ending latched at HandoffLatched.
	void runApprovedSequence()
	{
		armAndAcceptHandoff();
		session.latchHandoff(handoffClaim(accepted_cycle), now);
	}
};

const LandingSession::Record &rec(const Vehicle &vehicle) { return vehicle.session.record(); }

// ---------------------------------------------------------------------------------------------
// Acceptance criterion 1: one armed session records the pre-Arm position, not Home or the planned
// home, and records the accepted Phase 3 handoff position and yaw.
// ---------------------------------------------------------------------------------------------

// The pre-Arm capture must be an estimate the record observed *while disarmed*, and the Arm cycle
// must not be able to supply one: the arm command and the estimator publish interleave, so the
// estimate current on that cycle may postdate the arming edge. Every fixture below therefore arms
// with a fresh, valid, deliberately distinct post-Arm position, and requires the disarmed position
// to be the one frozen.
void checkPreArmCapture()
{
	Vehicle vehicle;
	vehicle.now = kT0 - 1'000'000;
	vehicle.disconnect(); // an earlier disarmed estimate, which must not win

	vehicle.now = kT0 - 300'000;
	vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
			       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));

	vehicle.now = kT0;
	vehicle.arm();

	const LandingSession::Record &record = rec(vehicle);

	check("pre_arm_capture_is_the_latest_estimate_observed_while_disarmed",
	      record.pre_arm_valid
	      && record.pre_arm_latitude_deg == kPreArmLat && record.pre_arm_longitude_deg == kPreArmLon
	      && record.pre_arm_local_x_m == kPreArmX && record.pre_arm_local_y_m == kPreArmY,
	      "the frozen capture is not the latest estimate observed while disarmed");

	// The whole point of the capture rule: the estimate the Arm cycle is publishing may have been
	// produced after the arm command reached PX4, so freezing it would record a post-Arm position.
	check("pre_arm_capture_ignores_the_estimate_presented_on_the_arm_cycle",
	      record.pre_arm_valid
	      && record.pre_arm_latitude_deg != kArmCycleLat && record.pre_arm_local_x_m != kArmCycleX
	      && record.pre_arm_local_y_m != kArmCycleY && record.pre_arm_timestamp != kT0,
	      "the Arm cycle's own estimate was frozen as the pre-Arm capture");

	check("pre_arm_capture_is_not_home_or_the_planned_home",
	      record.pre_arm_latitude_deg != kOriginLat && record.pre_arm_longitude_deg != kOriginLon
	      && record.pre_arm_latitude_deg != kPlannedHomeLat && record.pre_arm_longitude_deg != kPlannedHomeLon,
	      "the frozen capture is the estimator origin (PX4 Home) or the QGC planned home");

	// The origin is recorded alongside the capture so a later frame change is detectable, and it
	// is explicitly not the captured point.
	check("pre_arm_capture_is_distinct_from_the_recorded_origin",
	      record.origin.valid && record.origin.latitude_deg == kOriginLat
	      && record.pre_arm_latitude_deg != record.origin.latitude_deg,
	      "the captured point and the recorded origin are the same place");

	checkEqual("pre_arm_capture_timestamp_is_the_disarmed_estimator_sample_time",
		   record.pre_arm_timestamp, kT0 - 300'000);
	checkEqual("first_armed_session_has_session_id_one", record.armed_session_id, 1);
	checkEqual("first_armed_session_reports_no_rearm", record.reason, LandingSession::REASON_NONE);
	check("armed_session_is_open_but_not_yet_valid",
	      record.state == static_cast<uint8_t>(LandingSession::State::Armed) && !record.valid
	      && !record.handoff_valid,
	      "an armed session that has not seen a handoff must not be reported valid");
}

// Tracking the newest disarmed estimate is not a fallback: it is the only capture source. These
// observations pin the parts of that rule the capture-identity fixture above cannot show — newest
// wins over oldest, and an unusable or over-age cycle neither becomes the capture nor displaces a
// usable candidate.
void checkDisarmedEstimateTracking()
{
	// Two distinct disarmed estimates, both still inside the freshness bound when the vehicle arms,
	// with a third, fresher estimate presented on the Arm cycle itself.
	Vehicle vehicle;
	vehicle.now = kT0 - 400'000;
	vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
			       vehicle.observed(kEarlyLat, kEarlyLon, kEarlyX, kEarlyY));

	vehicle.now = kT0 - 100'000;
	vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
			       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));

	vehicle.now = kT0;
	vehicle.arm();

	const LandingSession::Record &record = rec(vehicle);

	check("pre_arm_capture_is_not_the_first_disarmed_estimate",
	      record.pre_arm_valid && record.pre_arm_latitude_deg == kPreArmLat
	      && record.pre_arm_latitude_deg != kEarlyLat && record.pre_arm_local_x_m != kEarlyX,
	      "a first-wins pick froze the earliest disarmed estimate instead of the latest");

	check("armed_session_with_a_disarmed_capture_is_open_but_not_yet_valid",
	      record.state == static_cast<uint8_t>(LandingSession::State::Armed) && !record.valid
	      && !record.handoff_valid,
	      "a disarmed capture must arm the session without making it valid");

	// An over-age disarmed estimate is not a candidate: a session whose only disarmed observation is
	// stale is refused rather than mis-captured.
	Vehicle stale;
	stale.now = kT0 - (kTtl + 1);
	stale.session.update(stale.now, false, false, false, stale.boot_nonce,
			     stale.observed(kEarlyLat, kEarlyLon, kEarlyX, kEarlyY));

	stale.now = kT0;
	stale.arm();

	check("a_stale_disarmed_estimate_is_not_a_capture_candidate",
	      !rec(stale).pre_arm_valid
	      && rec(stale).state == static_cast<uint8_t>(LandingSession::State::Invalid)
	      && rec(stale).reason == LandingSession::REASON_STALE_POSITION,
	      "an estimate outside the freshness bound was frozen as the pre-Arm capture");

	// A cycle the estimator cannot be trusted on keeps the previous candidate rather than replacing
	// it with garbage: the capture stays the last usable disarmed estimate.
	const struct {
		const char *name;
		double latitude_deg;
		float local_x_m;
		bool valid;
		int64_t timestamp_offset;
	} unusable[] = {
		{"non_finite", NAN, kPreArmX, true, -100'000},
		{"future_dated", kPreArmLat, kPreArmX, true, +1},
		{"explicitly_invalid", kPreArmLat, kPreArmX, false, -100'000},
		{"non_finite_local", kPreArmLat, INFINITY, true, -100'000},
	};

	for (const auto &cycle : unusable) {
		Vehicle candidate;
		candidate.now = kT0 - 400'000;
		candidate.session.update(candidate.now, false, false, false, candidate.boot_nonce,
					 candidate.observed(kEarlyLat, kEarlyLon, kEarlyX, kEarlyY));

		candidate.now = kT0 - 100'000;
		LandingSession::Sample bad = candidate.observed(cycle.latitude_deg, kEarlyLon, cycle.local_x_m,
					       kEarlyY, kT0 + cycle.timestamp_offset);
		bad.valid = cycle.valid;
		candidate.session.update(candidate.now, false, false, false, candidate.boot_nonce, bad);

		candidate.now = kT0;
		candidate.arm();

		check(std::string("a_") + cycle.name + "_disarmed_estimate_is_not_a_capture_candidate",
		      rec(candidate).pre_arm_latitude_deg == kEarlyLat
		      && rec(candidate).pre_arm_local_x_m == kEarlyX
		      && rec(candidate).pre_arm_timestamp == kT0 - 400'000
		      && rec(candidate).state == static_cast<uint8_t>(LandingSession::State::Armed),
		      "an untrustworthy disarmed cycle displaced a usable capture candidate");
	}

	// With no disarmed observation at all there is no pre-Arm position, and the Arm cycle's own
	// estimate is not a substitute for one: the session is refused rather than captured post-Arm.
	Vehicle none;
	none.now = kT0;
	none.arm();

	check("pre_arm_capture_without_a_disarmed_estimate_is_refused",
	      !rec(none).pre_arm_valid && !rec(none).valid
	      && rec(none).state == static_cast<uint8_t>(LandingSession::State::Invalid)
	      && rec(none).reason == LandingSession::REASON_PRE_ARM_CAPTURE_MISSING,
	      "an Arm transition with no disarmed observation produced a capture from the Arm cycle");
}

// "Observed while disarmed" is a property of where the candidate store is *written*, which is the
// one thing the capture-identity fixtures above cannot show: they only constrain where it is read.
// A store that also accepted armed observations would let an earlier armed session's position be
// frozen as the new session's pre-Arm capture, published as usable geometry — the exact substitution
// acceptance criterion 1 forbids — and every fixture above would still pass, because in each of them
// a legitimately disarmed observation is available and wins.
//
// The fixture below arms a new session while an armed observation from the previous session is
// still inside the freshness bound, so a store that held it would have to freeze it. The real store
// must hold nothing, because nothing was observed while disarmed.
void checkArmedObservationsAreNeverCaptured()
{
	Vehicle vehicle;
	vehicle.now = kT0;
	vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
			       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));
	vehicle.now = kT0 + 20'000;
	vehicle.arm(); // session 1 freezes a legitimately disarmed estimate

	// An armed cycle publishing a fresh estimate somewhere else entirely: in flight, this is a
	// position the vehicle only ever had after Arm.
	vehicle.now = kT0 + 400'000;
	vehicle.session.update(vehicle.now, true, true, false, vehicle.boot_nonce,
			       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

	// Leaving the chain invalidates session 1 but does not touch the store. It is `clearCaptures()`
	// on an arm edge that empties it, and that runs *after* the candidate has been read, so a store
	// which had accepted this armed observation would still be holding it at the re-arm below.
	vehicle.now = kT0 + 420'000;
	vehicle.session.update(vehicle.now, true, false, false, vehicle.boot_nonce,
			       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

	vehicle.now = kT0 + 700'000; // a disarm the estimator cannot be trusted on, so nothing refills
	LandingSession::Sample unusable = vehicle.observed(kEarlyLat, kEarlyLon, kEarlyX, kEarlyY);
	unusable.valid = false;
	vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce, unusable);

	vehicle.now = kT0 + 720'000;
	vehicle.arm();

	check("pre_arm_capture_is_never_an_estimate_observed_while_armed",
	      !rec(vehicle).pre_arm_valid && !rec(vehicle).valid
	      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid)
	      && rec(vehicle).reason == LandingSession::REASON_PRE_ARM_CAPTURE_MISSING
	      && rec(vehicle).pre_arm_latitude_deg != kHandoffLat
	      && rec(vehicle).pre_arm_local_x_m != kHandoffX,
	      "an estimate the estimator produced while armed was frozen as the pre-Arm capture");

	// ...and the refusal was about the source, not a re-arm path that has stopped working: a
	// later genuinely disarmed observation is still a legal capture.
	vehicle.now += 20'000;
	vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
			       vehicle.observed(kEarlyLat, kEarlyLon, kEarlyX, kEarlyY));
	vehicle.now += 20'000;
	vehicle.arm();

	check("a_disarmed_observation_still_captures_after_that_refusal",
	      rec(vehicle).pre_arm_valid && rec(vehicle).pre_arm_latitude_deg == kEarlyLat
	      && rec(vehicle).pre_arm_local_x_m == kEarlyX
	      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Armed),
	      "a later disarmed observation was refused, so the re-arm path itself is broken");
}

void checkHandoffCapture()
{
	Vehicle vehicle;
	vehicle.runApprovedSequence();

	const LandingSession::Record &record = rec(vehicle);

	check("handoff_records_the_accepted_position_and_yaw",
	      record.handoff_valid && record.valid
	      && record.state == static_cast<uint8_t>(LandingSession::State::HandoffLatched)
	      && record.handoff_latitude_deg == kHandoffLat && record.handoff_longitude_deg == kHandoffLon
	      && record.handoff_local_x_m == kHandoffX && record.handoff_local_y_m == kHandoffY
	      && record.handoff_heading_rad_ned == kHandoffHeadingRad,
	      "the accepted Phase 3 handoff position or yaw was not recorded");

	// The acceptance is only observed on the cycle after the one that accepted it, by which time
	// the vehicle has run further down the runway. The recorded position must be the one the
	// accepted yaw describes, not the one the observing cycle happens to be publishing.
	check("handoff_records_the_position_of_the_acceptance_cycle_not_the_observing_cycle",
	      record.handoff_latitude_deg != kMovedLat && record.handoff_longitude_deg != kMovedLon
	      && record.handoff_local_x_m != kMovedX && record.handoff_local_y_m != kMovedY
	      && record.handoff_timestamp == vehicle.accepted_cycle
	      && record.handoff_timestamp < vehicle.now,
	      "the handoff capture moved with the vehicle after the handoff was accepted");

	checkEqual("handoff_records_the_accepted_sender_session", record.handoff_sender_session_id, kHandoffSenderSession);
	checkEqual("handoff_records_the_accepted_sequence", record.handoff_sequence, kHandoffSequence);
	checkEqual("handoff_records_the_arm_boot_nonce", record.handoff_px4_boot_nonce, kBootNonce);

	// Both captures describe the same armed session, and the pre-Arm point is untouched by the
	// handoff.
	check("handoff_extends_the_same_session_that_holds_the_pre_arm_capture",
	      record.pre_arm_valid && record.pre_arm_latitude_deg == kPreArmLat
	      && record.pre_arm_timestamp < record.handoff_timestamp,
	      "the handoff did not extend the armed session's existing pre-Arm capture");

	// Write-once: the accepted handoff stays present on the source topic and is re-presented on
	// every later cycle, none of which is the acceptance cycle. Those repeats must be ignored —
	// not treated as a cycle mismatch, and not allowed to replace the capture with the position the
	// vehicle has moved to since.
	const uint64_t latched_at = record.handoff_timestamp;
	vehicle.now += 1'000'000;
	vehicle.armedCycle(vehicle.movedEstimate(vehicle.now));
	vehicle.session.latchHandoff(vehicle.handoffClaim(vehicle.accepted_cycle), vehicle.now);

	// Write-once means the duplicate is *ignored*, not that it kills the record: the retained
	// coordinates alone cannot distinguish "kept the accepted capture" from "invalidated the
	// session and left the old values behind", so the state, validity and reason are asserted too.
	check("handoff_capture_is_write_once",
	      rec(vehicle).handoff_latitude_deg == kHandoffLat && rec(vehicle).handoff_timestamp == latched_at
	      && rec(vehicle).handoff_local_x_m == kHandoffX
	      && rec(vehicle).handoff_valid && rec(vehicle).valid
	      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::HandoffLatched)
	      && rec(vehicle).reason == LandingSession::REASON_NONE,
	      "a later handoff claim overwrote the accepted capture or invalidated the record");
}

void checkRecordLifetimeAcrossTheMission()
{
	Vehicle vehicle;
	vehicle.runApprovedSequence();

	const LandingSession::Record &at_handoff = rec(vehicle);
	const double latched_lat = at_handoff.handoff_latitude_deg;
	const float latched_x = at_handoff.handoff_local_x_m;
	const float latched_heading = at_handoff.handoff_heading_rad_ned;
	const uint64_t latched_timestamp = at_handoff.handoff_timestamp;

	// Takeoff and the landing mission: many in-chain cycles with the vehicle moving away.
	for (int i = 1; i <= 400; ++i) {
		vehicle.now = kT0 + 3'000'000 + static_cast<uint64_t>(i) * 20'000;
		vehicle.session.update(vehicle.now, true, true, false, vehicle.boot_nonce,
				       makeSample(kHandoffLat + 0.0001 * i, kHandoffLon + 0.0002 * i,
						  kHandoffX + 1.5f * i, kHandoffY + 0.75f * i, vehicle.now, vehicle.reference));
	}

	const LandingSession::Record &record = rec(vehicle);

	check("record_survives_handoff_takeoff_and_the_landing_mission",
	      record.valid && record.state == static_cast<uint8_t>(LandingSession::State::HandoffLatched)
	      && record.handoff_latitude_deg == latched_lat && record.handoff_local_x_m == latched_x
	      && record.handoff_heading_rad_ned == latched_heading && record.handoff_timestamp == latched_timestamp
	      && record.pre_arm_latitude_deg == kPreArmLat,
	      "the record did not remain valid and unchanged through the mission");

	checkEqual("in_chain_motion_does_not_count_as_an_origin_refresh", record.origin_refresh_count, 0);
}

// ---------------------------------------------------------------------------------------------
// Acceptance criterion 2: non-finite, stale, mismatched-boot, mismatched-session and
// incompatible-origin inputs are rejected before a valid record is published.
// ---------------------------------------------------------------------------------------------

void checkPreArmRejections()
{
	// The Arm cycle is never a capture source, so an untrustworthy estimate can only be rejected
	// where it is actually observed: on the disarmed cycle that carries it. Each fixture below
	// therefore presents the bad estimate while disarmed and then arms.

	// A disarmed estimate that was usable when the record observed it, but has aged past the
	// freshness bound by the time the vehicle arms, cannot describe where the vehicle was when the
	// session started. It is refused rather than frozen.
	{
		Vehicle vehicle;
		vehicle.now = kT0 - (kTtl + 1);
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
				       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));
		vehicle.now = kT0;
		vehicle.arm();

		check("stale_disarmed_estimate_is_refused_at_the_arm_transition",
		      rec(vehicle).reason == LandingSession::REASON_STALE_POSITION && !rec(vehicle).pre_arm_valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "an estimate that had aged out by the Arm transition was frozen as the pre-Arm capture");
	}

	// An estimate the record could not trust even when it was published never becomes a candidate,
	// so a session whose only disarmed observation was one of these has no pre-Arm position at all.
	// Freezing a position from the Arm cycle instead would defeat the whole capture rule.
	const struct {
		const char *name;
		double latitude_deg;
		float local_y_m;
		bool valid;
		uint64_t timestamp_offset;
	} untrustworthy[] = {
		{"non_finite", NAN, kPreArmY, true, 0},
		{"non_finite_local", kPreArmLat, INFINITY, true, 0},
		{"future_dated", kPreArmLat, kPreArmY, true, +1},
		{"explicitly_invalid", kPreArmLat, kPreArmY, false, 0},
	};

	for (const auto &cycle : untrustworthy) {
		Vehicle vehicle;
		vehicle.now = kT0 - 100'000;
		LandingSession::Sample bad = vehicle.observed(cycle.latitude_deg, kPreArmLon, kPreArmX, kPreArmY,
							      vehicle.now + cycle.timestamp_offset);
		bad.local_y_m = cycle.local_y_m;
		bad.valid = cycle.valid;
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce, bad);

		vehicle.now = kT0;
		vehicle.arm();

		check(std::string("a_") + cycle.name + "_disarmed_estimate_is_refused_at_the_arm_transition",
		      rec(vehicle).reason == LandingSession::REASON_PRE_ARM_CAPTURE_MISSING
		      && !rec(vehicle).pre_arm_valid && !rec(vehicle).valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "an untrustworthy disarmed estimate produced a pre-Arm capture");
	}

	// An origin that the estimator has not published cannot anchor the capture frame, so the
	// capture is refused even though the position itself is finite and fresh.
	{
		Vehicle vehicle;
		vehicle.now = kT0 - 100'000;
		LandingSession::Sample bad = vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY);
		bad.origin = LandingSession::Origin{};
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce, bad);

		vehicle.now = kT0;
		vehicle.arm();

		check("pre_arm_capture_without_an_estimator_origin_is_rejected",
		      rec(vehicle).reason == LandingSession::REASON_ORIGIN_MISMATCH && !rec(vehicle).pre_arm_valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "a capture was frozen without a usable estimator origin");
	}
}

void checkHandoffRejections()
{
	// A handoff offered while no armed session is open.
	{
		Vehicle vehicle;
		vehicle.session.latchHandoff(vehicle.handoffClaim(kT0), vehicle.now);

		check("handoff_without_an_armed_session_is_rejected_as_a_session_mismatch",
		      rec(vehicle).reason == LandingSession::REASON_SESSION_MISMATCH && !rec(vehicle).valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "a handoff was accepted with no open armed session");
	}

	// A handoff stamped before this session's Arm transition belongs to another session.
	{
		Vehicle vehicle;
		vehicle.now = kT0 - 100'000;
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
				       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));
		vehicle.now = kT0;
		vehicle.arm();

		const uint64_t before_arm = kT0 - 1;
		vehicle.session.latchHandoff(vehicle.handoffClaim(before_arm), vehicle.now);

		check("handoff_that_predates_the_arm_transition_is_rejected_as_a_session_mismatch",
		      rec(vehicle).reason == LandingSession::REASON_SESSION_MISMATCH && !rec(vehicle).handoff_valid,
		      "a handoff stamped before Arm was accepted into this session");
	}

	// An acceptance the record cannot resolve back to a cycle it observed. This is the timing
	// failure the record must refuse rather than paper over: there is no estimate on the record
	// that describes the cycle named by the claim, so any capture would be invented.
	{
		Vehicle vehicle;
		vehicle.armAndAcceptHandoff();
		vehicle.accepted_cycle = kT0 + 1'000'000 - 1; // an acceptance the record never observed

		vehicle.session.latchHandoff(vehicle.handoffClaim(vehicle.accepted_cycle), vehicle.now);

		check("handoff_from_a_cycle_the_record_did_not_observe_is_rejected",
		      rec(vehicle).reason == LandingSession::REASON_SESSION_MISMATCH && !rec(vehicle).handoff_valid
		      && !rec(vehicle).valid,
		      "a handoff was paired with an estimate from a cycle the record never observed");
	}

	// A different PX4 boot identity.
	{
		Vehicle vehicle;
		vehicle.armAndAcceptHandoff();

		LandingSession::Handoff handoff = vehicle.handoffClaim(vehicle.accepted_cycle);
		handoff.px4_boot_nonce = kSecondBootNonce;
		vehicle.session.latchHandoff(handoff, vehicle.now);

		check("handoff_with_a_mismatched_boot_nonce_is_rejected",
		      rec(vehicle).reason == LandingSession::REASON_BOOT_MISMATCH && !rec(vehicle).handoff_valid,
		      "a handoff from a different PX4 boot was accepted");
	}

	// No PX4-owned boot identity at all: the claim cannot be shown to belong to this boot.
	{
		Vehicle vehicle;
		vehicle.boot_nonce = 0;
		vehicle.armAndAcceptHandoff();

		vehicle.session.latchHandoff(vehicle.handoffClaim(vehicle.accepted_cycle), vehicle.now);

		check("handoff_without_a_px4_boot_identity_is_rejected",
		      rec(vehicle).reason == LandingSession::REASON_BOOT_IDENTITY_UNAVAILABLE && !rec(vehicle).handoff_valid,
		      "a handoff was accepted while no PX4 boot identity was known");
	}

	// The two captures were taken in different local frames: the estimator's local origin moves
	// between the pre-Arm capture and the cycle that accepts the handoff.
	{
		Vehicle vehicle;
		vehicle.now = kT0 - 300'000;
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
				       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));
		vehicle.now = kT0;
		vehicle.arm();

		vehicle.reference = makeOrigin(kOriginLat, kOriginLon, 2'000, 1); // a later xy_reset_counter
		vehicle.now = kT0 + 1'000'000;
		vehicle.acceptHandoffCycle();
		vehicle.now = kT0 + 1'020'000;
		vehicle.armedCycle(vehicle.movedEstimate(vehicle.now));

		vehicle.session.latchHandoff(vehicle.handoffClaim(vehicle.accepted_cycle), vehicle.now);

		// The rejected handoff must not damage the pre-Arm capture, but the invalidated record must
		// also stop claiming that capture is usable: the point is retained only as a diagnostic
		// trace alongside the reason.
		check("handoff_in_an_incompatible_estimator_origin_is_rejected",
		      rec(vehicle).reason == LandingSession::REASON_ORIGIN_MISMATCH && !rec(vehicle).handoff_valid
		      && !rec(vehicle).valid
		      && rec(vehicle).pre_arm_latitude_deg == kPreArmLat && rec(vehicle).pre_arm_local_x_m == kPreArmX
		      && !rec(vehicle).pre_arm_valid,
		      "a rejected handoff changed the pre-Arm point, or the invalidated record still reports it usable");
	}

	// A non-finite accepted heading.
	{
		Vehicle vehicle;
		vehicle.armAndAcceptHandoff();

		LandingSession::Handoff handoff = vehicle.handoffClaim(vehicle.accepted_cycle);
		handoff.heading_rad_ned = NAN;
		vehicle.session.latchHandoff(handoff, vehicle.now);

		check("handoff_with_a_non_finite_heading_is_rejected",
		      rec(vehicle).reason == LandingSession::REASON_NON_FINITE && !rec(vehicle).handoff_valid,
		      "a non-finite handoff yaw was recorded");
	}

	// An acceptance from a cycle whose estimate is no longer current. The claim may resolve to a
	// cycle the record observed, but that observation cannot describe the vehicle at acceptance.
	{
		Vehicle vehicle;
		vehicle.armAndAcceptHandoff();
		vehicle.now = vehicle.accepted_cycle + kTtl + 1; // the loop stalled past the freshness bound

		vehicle.session.latchHandoff(vehicle.handoffClaim(vehicle.accepted_cycle), vehicle.now);

		check("handoff_with_a_stale_acceptance_cycle_estimate_is_rejected",
		      rec(vehicle).reason == LandingSession::REASON_STALE_POSITION && !rec(vehicle).handoff_valid,
		      "a stale estimate was recorded as the handoff capture");
	}

	// An acceptance from a cycle on which the estimator had no usable fix at all.
	{
		Vehicle vehicle;
		vehicle.now = kT0 - 300'000;
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
				       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));
		vehicle.now = kT0;
		vehicle.arm();

		vehicle.now = kT0 + 1'000'000;
		LandingSession::Sample unusable = vehicle.handoffEstimate(vehicle.now);
		unusable.valid = false;
		vehicle.armedCycle(unusable);
		vehicle.accepted_cycle = vehicle.now;

		vehicle.now += 20'000;
		vehicle.armedCycle(vehicle.movedEstimate(vehicle.now));
		vehicle.session.latchHandoff(vehicle.handoffClaim(vehicle.accepted_cycle), vehicle.now);

		check("handoff_accepted_without_a_valid_position_is_rejected",
		      rec(vehicle).reason == LandingSession::REASON_NO_VALID_POSITION && !rec(vehicle).handoff_valid,
		      "a handoff was recorded from an acceptance cycle with no valid estimate");
	}

	// A claim the owner never validated is not evidence of a handoff.
	{
		Vehicle vehicle;
		vehicle.armAndAcceptHandoff();

		LandingSession::Handoff handoff = vehicle.handoffClaim(vehicle.accepted_cycle);
		handoff.valid = false;
		vehicle.session.latchHandoff(handoff, vehicle.now);

		check("invalid_handoff_claim_is_ignored_rather_than_recorded",
		      rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Armed) && !rec(vehicle).handoff_valid
		      && rec(vehicle).reason == LandingSession::REASON_NONE && rec(vehicle).pre_arm_valid,
		      "an invalid handoff claim changed the record");
	}
}

// ---------------------------------------------------------------------------------------------
// Acceptance criterion 3: invalidation paths and the local-origin refresh.
// ---------------------------------------------------------------------------------------------

void checkInvalidationPaths()
{
	// Disarm.
	{
		Vehicle vehicle;
		vehicle.runApprovedSequence();

		vehicle.now += 1'000'000;
		const LandingSession::Sample after = vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY);
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce, after);

		check("disarm_closes_the_session_and_clears_both_captures",
		      rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Idle)
		      && rec(vehicle).reason == LandingSession::REASON_DISARMED && !rec(vehicle).valid
		      && !rec(vehicle).pre_arm_valid && !rec(vehicle).handoff_valid,
		      "a disarm left a capture or a valid record behind");
	}

	// Rearm: the previous session's captures must not be reused, and the new session is distinct.
	{
		Vehicle vehicle;
		vehicle.runApprovedSequence();

		// A fresh disarmed estimate after the disarm, and a differently-placed estimate on the Arm
		// cycle itself, so the new session's capture can only have come from the disarmed one.
		vehicle.now += 1'000'000;
		const double rearm_lat = kEarlyLat;
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
				       vehicle.observed(rearm_lat, kEarlyLon, kEarlyX, kEarlyY));

		vehicle.now += 20'000;
		vehicle.session.update(vehicle.now, true, true, false, vehicle.boot_nonce,
				       vehicle.observed(kArmCycleLat, kArmCycleLon, kArmCycleX, kArmCycleY));

		check("rearm_starts_a_new_session_and_discards_the_previous_captures",
		      rec(vehicle).armed_session_id == 2 && !rec(vehicle).handoff_valid
		      && rec(vehicle).pre_arm_latitude_deg == rearm_lat
		      && rec(vehicle).pre_arm_latitude_deg != kPreArmLat
		      && rec(vehicle).pre_arm_latitude_deg != kArmCycleLat
		      && rec(vehicle).reason == LandingSession::REASON_REARM && !rec(vehicle).valid,
		      "a rearm reused a capture or a handoff from the previous armed session");
	}

	// Reboot: a different PX4 boot identity under a live record.
	{
		Vehicle vehicle;
		vehicle.runApprovedSequence();

		vehicle.now += 1'000'000;
		vehicle.session.update(vehicle.now, true, true, false, kSecondBootNonce,
				       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

		check("reboot_invalidates_the_record",
		      rec(vehicle).reason == LandingSession::REASON_REBOOT && !rec(vehicle).valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "a changed PX4 boot identity did not invalidate the record");
	}

	// Reboot observed before the next Arm must stay visible rather than being relabelled a disarm.
	{
		Vehicle vehicle;
		vehicle.now = kT0;
		vehicle.disconnect();
		vehicle.session.update(vehicle.now, false, false, false, kSecondBootNonce,
				       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));

		check("reboot_while_disarmed_is_not_relabelled_as_a_disarm",
		      rec(vehicle).reason == LandingSession::REASON_REBOOT
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "a reboot detected while disarmed was reported as an ordinary disarm");
	}

	// Manual abort of the landing, inside the approved chain.
	{
		Vehicle vehicle;
		vehicle.runApprovedSequence();

		vehicle.now += 1'000'000;
		vehicle.session.update(vehicle.now, true, true, true, vehicle.boot_nonce,
				       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

		check("manual_abort_invalidates_the_record",
		      rec(vehicle).reason == LandingSession::REASON_MANUAL_ABORT && !rec(vehicle).valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "a manual abort did not invalidate the record");
	}

	// Leaving the approved chain.
	{
		Vehicle vehicle;
		vehicle.runApprovedSequence();

		vehicle.now += 1'000'000;
		vehicle.session.update(vehicle.now, true, false, false, vehicle.boot_nonce,
				       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

		check("leaving_the_approved_chain_invalidates_the_record",
		      rec(vehicle).reason == LandingSession::REASON_CHAIN_EXIT && !rec(vehicle).valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "a navigation-state exit from the chain left the record valid");
	}

	// A chain exit before the handoff must also close the armed session.
	{
		Vehicle vehicle;
		vehicle.now = kT0 - 100'000;
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
				       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));
		vehicle.now = kT0;
		vehicle.arm();
		vehicle.now += 20'000;
		vehicle.session.update(vehicle.now, true, false, false, vehicle.boot_nonce,
				       vehicle.observed(kArmCycleLat, kArmCycleLon, kArmCycleX, kArmCycleY));

		check("chain_exit_before_the_handoff_ends_the_armed_session",
		      rec(vehicle).reason == LandingSession::REASON_CHAIN_EXIT && !rec(vehicle).pre_arm_valid
		      && !rec(vehicle).valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "an armed session survived leaving the approved chain");
	}

	// The first cause is kept: a later symptom must not overwrite what an operator needs to see.
	{
		Vehicle vehicle;
		vehicle.runApprovedSequence();

		vehicle.now += 1'000'000;
		vehicle.session.update(vehicle.now, true, false, false, vehicle.boot_nonce,
				       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));
		vehicle.now += 1'000'000;
		vehicle.session.update(vehicle.now, true, true, true, kSecondBootNonce,
				       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

		check("invalidated_record_is_terminal_for_its_armed_session",
		      rec(vehicle).reason == LandingSession::REASON_CHAIN_EXIT && !rec(vehicle).valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "a later symptom overwrote the first invalidation reason");
	}

	// ...but a rearm is a fresh session, not a permanently poisoned vehicle. The first session is
	// invalidated by a chain exit, is disarmed, and the next arm still captures from an estimate
	// observed while disarmed.
	{
		Vehicle vehicle;
		vehicle.now = kT0 - 100'000;
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
				       vehicle.observed(kPreArmLat, kPreArmLon, kPreArmX, kPreArmY));
		vehicle.now = kT0;
		vehicle.arm();
		vehicle.now += 20'000;
		vehicle.session.update(vehicle.now, true, false, false, vehicle.boot_nonce,
				       vehicle.observed(kArmCycleLat, kArmCycleLon, kArmCycleX, kArmCycleY));
		const uint8_t first_reason = rec(vehicle).reason;

		vehicle.now += 20'000;
		vehicle.session.update(vehicle.now, false, false, false, vehicle.boot_nonce,
				       vehicle.observed(kEarlyLat, kEarlyLon, kEarlyX, kEarlyY));
		vehicle.now += 20'000;
		vehicle.arm();

		check("rearm_clears_an_invalidated_record",
		      first_reason == LandingSession::REASON_CHAIN_EXIT
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Armed)
		      && rec(vehicle).pre_arm_valid && rec(vehicle).pre_arm_latitude_deg == kEarlyLat
		      && rec(vehicle).reason == LandingSession::REASON_REARM
		      && rec(vehicle).armed_session_id == 2 && !rec(vehicle).valid,
		      "an invalidated record blocked the next armed session");
	}

	// The invariant a later consumer actually relies on, asserted across every invalidation path:
	// once invalidated, no capture on the record may still claim to be usable.
	const struct {
		const char *name;
		bool chain_ok;
		bool manual_abort;
		uint64_t boot_nonce;
	} paths[] = {
		{"manual_abort", true, true, kBootNonce},
		{"chain_exit", false, false, kBootNonce},
		{"reboot", true, false, kSecondBootNonce},
	};

	for (const auto &path : paths) {
		Vehicle vehicle;
		vehicle.runApprovedSequence();
		vehicle.now += 1'000'000;
		vehicle.session.update(vehicle.now, true, path.chain_ok, path.manual_abort, path.boot_nonce,
				       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

		check(std::string("invalidated_record_never_claims_a_usable_capture_after_") + path.name,
		      !rec(vehicle).valid && !rec(vehicle).pre_arm_valid && !rec(vehicle).handoff_valid
		      && !rec(vehicle).refreshed_valid
		      && rec(vehicle).state == static_cast<uint8_t>(LandingSession::State::Invalid),
		      "an invalidated record still reported a usable capture");
	}
}

void checkOriginRefresh()
{
	// The captures are locked as WGS84. A later origin change must be reported as a reprojection
	// of those locked points into the new frame, and must never rewrite them.
	Vehicle vehicle;
	vehicle.runApprovedSequence();

	const uint64_t latched_pre_arm_timestamp = rec(vehicle).pre_arm_timestamp;
	const uint64_t latched_handoff_timestamp = rec(vehicle).handoff_timestamp;

	// Value copies taken *before* any refresh. `record()` returns a reference to the live record,
	// so comparing the record with itself after the refresh would assert nothing.
	const bool latched_valid = rec(vehicle).valid;
	const uint8_t latched_state = rec(vehicle).state;
	const uint8_t latched_reason = rec(vehicle).reason;
	const bool latched_pre_arm_valid = rec(vehicle).pre_arm_valid;
	const bool latched_handoff_valid = rec(vehicle).handoff_valid;

	const double moved_lat = 47.400000;
	const double moved_lon = 8.550000;
	vehicle.reference = makeOrigin(moved_lat, moved_lon, 3'000, 1);

	vehicle.now += 1'000'000;
	vehicle.session.update(vehicle.now, true, true, false, vehicle.boot_nonce,
			       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

	const LandingSession::Record &record = rec(vehicle);

	check("local_origin_refresh_is_reported_once",
	      record.origin_refresh_count == 1 && record.refreshed_valid
	      && record.refreshed_origin.latitude_deg == moved_lat
	      && record.refreshed_origin.longitude_deg == moved_lon
	      && record.refreshed_origin.timestamp == 3'000 && record.refreshed_origin.xy_reset_counter == 1,
	      "the moved estimator origin was not reported");

	check("local_origin_refresh_never_replaces_a_captured_point",
	      record.pre_arm_latitude_deg == kPreArmLat && record.pre_arm_local_x_m == kPreArmX
	      && record.pre_arm_local_y_m == kPreArmY && record.pre_arm_timestamp == latched_pre_arm_timestamp
	      && record.handoff_latitude_deg == kHandoffLat && record.handoff_local_x_m == kHandoffX
	      && record.handoff_local_y_m == kHandoffY && record.handoff_timestamp == latched_handoff_timestamp
	      && record.valid
	      && record.state == static_cast<uint8_t>(LandingSession::State::HandoffLatched),
	      "the origin refresh rewrote a captured point or changed the record's validity");

	// Independent verification of the reprojection: an azimuthal-equidistant projection preserves
	// distance and azimuth *from its centre*, so the refreshed coordinates must agree with a
	// great-circle computation written independently of LandingSession::projectToLocal.
	const double pre_arm_distance = greatCircleDistance(moved_lat, moved_lon, kPreArmLat, kPreArmLon);
	const double handoff_distance = greatCircleDistance(moved_lat, moved_lon, kHandoffLat, kHandoffLon);

	checkNear("refreshed_pre_arm_point_preserves_its_distance_from_the_new_origin",
		  std::hypot(static_cast<double>(record.pre_arm_refreshed_local_x_m),
			     static_cast<double>(record.pre_arm_refreshed_local_y_m)),
		  pre_arm_distance, 0.05);

	checkNear("refreshed_handoff_point_preserves_its_distance_from_the_new_origin",
		  std::hypot(static_cast<double>(record.handoff_refreshed_local_x_m),
			     static_cast<double>(record.handoff_refreshed_local_y_m)),
		  handoff_distance, 0.05);

	checkNear("refreshed_point_preserves_its_azimuth_from_the_new_origin",
		  std::atan2(static_cast<double>(record.handoff_refreshed_local_y_m),
			     static_cast<double>(record.handoff_refreshed_local_x_m)),
		  initialBearing(moved_lat, moved_lon, kHandoffLat, kHandoffLon), 1e-3);

	// The refreshed coordinates genuinely describe the moved frame, not the original one.
	check("refreshed_coordinates_are_reprojected_not_copied",
	      record.pre_arm_refreshed_local_x_m != record.pre_arm_local_x_m
	      || record.pre_arm_refreshed_local_y_m != record.pre_arm_local_y_m,
	      "the refreshed coordinates are identical to the locked ones, so no reprojection happened");

	// A further cycle in the same moved frame is not a second refresh.
	vehicle.now += 1'000'000;
	vehicle.session.update(vehicle.now, true, true, false, vehicle.boot_nonce,
			       vehicle.observed(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY));

	checkEqual("local_origin_refresh_counts_only_real_origin_changes", rec(vehicle).origin_refresh_count, 1);
	check("a_repeated_refresh_does_not_move_a_captured_point",
	      rec(vehicle).pre_arm_local_x_m == kPreArmX && rec(vehicle).handoff_local_x_m == kHandoffX,
	      "a repeated refresh changed a captured point");

	// A stale sample cannot carry a refresh: the new frame would be anchored to an estimate that
	// is not current.
	{
		Vehicle stale;
		stale.runApprovedSequence();
		stale.reference = makeOrigin(48.0, 9.0, 4'000, 2);

		stale.now += 1'000'000;
		const uint64_t old = stale.now - (kTtl + 1);
		stale.session.update(stale.now, true, true, false, stale.boot_nonce,
				     makeSample(kHandoffLat, kHandoffLon, kHandoffX, kHandoffY, old, stale.reference));

		check("local_origin_refresh_requires_a_fresh_usable_sample",
		      rec(stale).origin_refresh_count == 0 && !rec(stale).refreshed_valid,
		      "a stale sample was accepted as the origin for a refresh");
	}

	// A refresh is not a new geometry command: it describes the captures, so it must leave the
	// record exactly as valid as it was — neither more nor less. The pre-refresh values are the
	// baseline, and that baseline is itself asserted valid so this observation can fail.
	// The record type carries no target, setpoint or command field at all; that half is asserted by
	// the Python module against the uORB message definition.
	check("a_local_origin_refresh_cannot_make_the_record_more_valid_than_it_was",
	      latched_valid && latched_state == static_cast<uint8_t>(LandingSession::State::HandoffLatched)
	      && rec(vehicle).valid == latched_valid
	      && rec(vehicle).state == latched_state
	      && rec(vehicle).reason == latched_reason
	      && rec(vehicle).pre_arm_valid == latched_pre_arm_valid
	      && rec(vehicle).handoff_valid == latched_handoff_valid,
	      "an origin refresh changed the record's validity, state, reason or capture usability");
}

} // namespace

int main()
{
	checkPreArmCapture();
	checkDisarmedEstimateTracking();
	checkArmedObservationsAreNeverCaptured();
	checkHandoffCapture();
	checkRecordLifetimeAcrossTheMission();
	checkPreArmRejections();
	checkHandoffRejections();
	checkInvalidationPaths();
	checkOriginRefresh();

	std::printf("SUMMARY checks=%zu failures=%d\n", g_names.size(), g_failures);
	return g_failures == 0 ? 0 : 1;
}
