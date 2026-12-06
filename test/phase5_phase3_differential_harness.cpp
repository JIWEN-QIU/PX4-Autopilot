/****************************************************************************
 *
 *   Phase 5 / Phase 3 differential harness.
 *
 *   The Phase 5 ownership work adds a registration facility, a reserved-token lifecycle and a
 *   complete-clear entry point to the wheel path. All of it lives behind one input the mode manager
 *   only ever fills in when `P5R_EN` is on: `Inputs::phase5_registry`. The claim this harness exists
 *   to test is narrow and total -- with that pointer left null, `Phase5Rollout::evaluate` makes
 *   exactly the decisions it made before any of the ownership work existed, on every input sequence,
 *   including the ones Phase 3 depends on.
 *
 *   Reading the code is not the proof. The same source now contains a facility, an allocation path
 *   and seven new `Verdict` fields, and a defect that changed one Phase 3 decision on one branch
 *   would still read as "the facility is inert". So the proof is differential and by execution: this
 *   harness prints a canonical trace of every decision the arbiter makes over a fixed battery of
 *   scenarios, and `test/phase5_phase3_differential_test.py` compiles it twice -- once against the
 *   pre-change sources preserved in `outputs/phase5_g005_implementation/baseline/` and once against
 *   the tree under test -- and requires the two outputs to be byte-identical.
 *
 *   Three rules make the comparison mean what it says:
 *
 *     * **Only the common surface is printed.** The trace names fields that exist in both versions;
 *       the new `frame_purpose` / `ownership_*` / `registry_*` fields are deliberately absent, because
 *       a difference in them is the intended change and would mask a difference in the fields that
 *       are not allowed to move.
 *     * **The facility is never attached.** Not one scene sets `phase5_registry`, which is what the
 *       mode manager does when `P5R_EN` is off. The pointer is the whole of the Phase 5 gate on this
 *       side, so leaving it null is the feature-off configuration rather than an approximation of it.
 *     * **Nothing is assumed about the answers.** The harness asserts almost nothing about what the
 *       arbiter decides; it records it. The few checks it does make are structural -- clamping
 *       direction, gate consistency, deferral fail-closed, and that two in-process runs of the same
 *       battery agree -- so that a trace which is identical for an uninteresting reason is not
 *       mistaken for a passing one.
 *
 *   Scenarios are the Phase 3-facing ones a rollout can present: a first valid frame after landing, a
 *   heading that jumps, a heading source that switches sign, image expiry, occlusion, stream loss,
 *   an invalid heading, a session mismatch, a session change under a live latch, manual override,
 *   missed consumer reads, a stalled consumer, a stop dwell paused by an invalid speed sample, a
 *   completed dwell, the four publish sites, a mode handoff, a module rebuild and a runway-control
 *   topic that goes stale.
 *
 ****************************************************************************/

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cinttypes>
#include <initializer_list>
#include <vector>

#include "Phase5Rollout.h"

namespace
{

using runwaytakeoff::Phase5Rollout;

using Verdict = Phase5Rollout::Verdict;
using Inputs = Phase5Rollout::Inputs;
using State = Phase5Rollout::State;
using WheelPublisher = Phase5Rollout::WheelPublisher;

// `Inputs::speed_sample_us` is the instant the horizontal speed is a measurement of. It exists in the
// tree under test and not in the preserved pre-change tree, and this one source file is compiled
// against both -- so the stamp cannot be written directly. A trait rather than a preprocessor branch,
// because "does this type have that member" is a question the compiler answers on either side and the
// answer is what decides whether there is a stamp to write.
//
// Writing it matters to the comparison and is not a convenience. The tree under test treats an
// unstamped sample as unmeasurable, so a harness that left the stamp at zero would drive the new
// build into its evidence-fault branch on every scene -- and the two traces would then differ
// everywhere, for a reason that is about the harness supplying an input no running estimator omits
// rather than about anything the change did. With a current stamp the comparison is between two
// builds reading the same flight.
//
// The member access is inside `decltype`, so it is never evaluated: it asks the compiler whether the
// member exists and nothing else. Written this way rather than with the traits headers because the
// include set is pinned to what the host needs, and this needs no library at all.
template <typename T, typename = void>
struct SpeedSampleStamp {
	static void write(T &, uint64_t) {}
};

template <typename T>
struct SpeedSampleStamp<T, decltype(void((*static_cast<T *>(nullptr)).speed_sample_us))> {
	static void write(T &in, uint64_t sample_us) { in.speed_sample_us = sample_us; }
};

// Stamped at the cycle the sample is read on, which is what the mode manager's own adapter does: it
// passes the estimator's `timestamp_sample` through, and a running estimator's newest sample is the
// current cycle's.
template <typename T>
void stampSpeedSampleUs(T &in, uint64_t now_us)
{
	SpeedSampleStamp<T>::write(in, now_us);
}

// The flight this battery is one rollout of. A second key is used by the session-change scenario.
constexpr uint64_t kSessionA = 0x5a5a0001ull;
constexpr uint64_t kSessionB = 0x5a5a0002ull;

// 50 Hz, which is the rate every controller reached through the mode dispatch runs at.
constexpr uint32_t kCycleUs = 20'000;
constexpr uint64_t kStartUs = 1'000'000;

int g_checks = 0;
int g_failures = 0;

void check(const char *name, bool passed, const char *detail = "")
{
	std::fprintf(stdout, "CHECK %s %s%s%s\n", name, passed ? "PASS" : "FAIL",
		     detail[0] != '\0' ? " " : "", detail);

	g_checks++;

	if (!passed) {
		g_failures++;
	}
}

void printFloat(std::FILE *out, float value)
{
	// NAN is spelled rather than formatted: `printf` is free to render a NaN as "nan", "-nan" or
	// "nan(0x...)", and a trace compared byte for byte cannot afford that freedom.
	if (std::isnan(value)) {
		std::fputs("NAN", out);

	} else if (std::isinf(value)) {
		std::fputs(value > 0.f ? "INF" : "-INF", out);

	} else {
		std::fprintf(out, "%.9g", static_cast<double>(value));
	}
}

// One cycle of input. Every field of `Inputs` that this battery varies is reachable through a setter;
// the rest keep the production defaults, so a scenario cannot accidentally assert a value the mode
// manager would never have written.
struct Step {
	Inputs in{};
	uint32_t dt_us{kCycleUs};
	uint16_t repeats{1};

	// How often the wheel consumer publishes `landing_gear_wheel`, in cycles: 1 is a consumer reading
	// every cycle, a larger number is one running slower than the arbiter, and 0 is one that has
	// stopped. It is the only evidence the arbiter has that a reset it published was read.
	uint16_t beat_every{1};

	// Whether the manager publishes `fixed_wing_runway_control` this cycle. A stalled topic is how the
	// consumer's own freshness bound -- and the second, publish-free route to a cleared cache -- is
	// reached without any neutral being sent.
	bool pub_stall{false};

	// Drop the arbiter's `State` and start again on this cycle, which is what a module rebuild looks
	// like from the arbiter's side: not a reset it was asked for, but a rollout that never happened as
	// far as this object is concerned.
	bool rebuild_state{false};

	Step &en(bool v) { in.enabled = v; return *this; }
	Step &armed(bool v) { in.armed = v; return *this; }
	Step &auto_en(bool v) { in.auto_enabled = v; return *this; }
	Step &landed(bool v) { in.landed = v; return *this; }
	Step &sess(bool valid, bool matches, uint64_t key)
	{
		in.session_valid = valid;
		in.session_matches = matches;
		in.session_key = key;
		return *this;
	}
	Step &recv(bool v) { in.evidence_received = v; return *this; }
	Step &fresh(bool v) { in.evidence_fresh = v; return *this; }
	Step &valid(bool v) { in.evidence_valid = v; return *this; }
	Step &ematch(bool v) { in.evidence_session_matches = v; return *this; }
	Step &head(float rad) { in.evidence_heading_rad_ned = rad; return *this; }
	Step &manual(bool v) { in.manual_override = v; return *this; }
	Step &spd(bool valid_sample, float m_s)
	{
		in.speed_valid = valid_sample;
		in.ground_speed_m_s = m_s;
		return *this;
	}
	Step &pub(WheelPublisher publisher) { in.publisher = publisher; return *this; }
	Step &beat(uint16_t every) { beat_every = every; return *this; }
	Step &stall_pub(bool v) { pub_stall = v; return *this; }
	Step &rebuild_here() { rebuild_state = true; return *this; }
	Step &every(uint32_t us) { dt_us = us; return *this; }
	Step &times(uint16_t n) { repeats = n; return *this; }
};

struct Scene {
	const char *name;
	std::vector<Step> steps;
};

// The prelude every scenario starts from: an armed vehicle in a mode that runs the landing
// controller, inside a valid session the evidence is bound to, sitting on the runway at taxi speed.
Step rollout()
{
	return Step{}.en(true).armed(true).auto_en(true).sess(true, true, kSessionA)
	       .recv(true).fresh(true).valid(true).ematch(true).spd(true, 8.f);
}

std::vector<Scene> buildScenes()
{
	std::vector<Scene> scenes;

	// --- the feature is off ---------------------------------------------------------------------
	// P5R_EN clear is the Phase 3 baseline: the arbiter reports the stock path and nothing else, on
	// the ground and in the air. This is the scenario that must not be able to move.
	{
		Scene s{"feature_off", {}};
		s.steps.push_back(Step{}.en(false).armed(true).auto_en(true).landed(false)
				  .sess(true, true, kSessionA).recv(true).fresh(true).valid(true).ematch(true)
				  .head(0.25f).spd(true, 12.f).times(20));
		s.steps.push_back(Step{}.en(false).armed(true).auto_en(true).landed(true)
				  .sess(true, true, kSessionA).recv(true).fresh(true).valid(true).ematch(true)
				  .head(0.25f).spd(true, 8.f).times(40));
		scenes.push_back(s);
	}

	// --- pre-landed: native owns ------------------------------------------------------------------
	{
		Scene s{"pre_landed_native_owns", {}};
		s.steps.push_back(rollout().landed(false).head(-0.6f).times(40));
		scenes.push_back(s);
	}

	// --- the first valid frame after touchdown ----------------------------------------------------
	// The arbiter has been inert for the whole approach; the landing flag flips and usable evidence is
	// already in hand. This is the first-frame case a reservation has to be able to serve.
	{
		Scene s{"post_landed_acquisition", {}};
		s.steps.push_back(rollout().landed(false).head(-0.6f).times(30));
		s.steps.push_back(rollout().landed(true).head(-0.6f).times(40));
		scenes.push_back(s);
	}

	// --- a heading that jumps ---------------------------------------------------------------------
	// Steps inside and outside the steering band, a wrap at the edge of the half-turn limit, and a
	// change of sign. Nothing here may produce a decision the baseline did not produce.
	{
		Scene s{"heading_jumps", {}};
		s.steps.push_back(rollout().landed(true).head(0.f).times(8));
		s.steps.push_back(rollout().landed(true).head(0.35f).times(8));
		s.steps.push_back(rollout().landed(true).head(-1.2f).times(8));
		s.steps.push_back(rollout().landed(true).head(3.0f).times(8));
		s.steps.push_back(rollout().landed(true).head(-3.0f).times(8));
		s.steps.push_back(rollout().landed(true).head(0.f).times(8));
		scenes.push_back(s);
	}

	// --- a heading source that switches -----------------------------------------------------------
	{
		Scene s{"heading_source_switch", {}};
		s.steps.push_back(rollout().landed(true).head(0.18f).times(10));
		s.steps.push_back(rollout().landed(true).head(-0.18f).times(10));
		s.steps.push_back(rollout().landed(true).head(0.18f).times(10));
		s.steps.push_back(rollout().landed(true).head(-0.18f).times(10));
		scenes.push_back(s);
	}

	// --- occlusion, then the image expiring -------------------------------------------------------
	// A frame keeps arriving but stops being usable, which is the expiry the arbiter has to treat as a
	// release rather than as a reason to hold the last heading.
	{
		Scene s{"image_expiry_occlusion", {}};
		s.steps.push_back(rollout().landed(true).head(0.2f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.2f).fresh(false).times(60));
		s.steps.push_back(rollout().landed(true).head(0.2f).times(20));
		scenes.push_back(s);
	}

	// --- the bridge going quiet, and coming back --------------------------------------------------
	{
		Scene s{"stream_loss_and_re_trust", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).recv(false).fresh(false).valid(false)
				  .ematch(false).times(60));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(30));
		scenes.push_back(s);
	}

	// --- a heading the gate rejected ---------------------------------------------------------------
	{
		Scene s{"invalid_heading_refused", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.9f).valid(false).times(40));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		scenes.push_back(s);
	}

	// --- the request belongs to another flight -----------------------------------------------------
	{
		Scene s{"session_mismatch", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).ematch(false).times(30));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		scenes.push_back(s);
	}

	// --- the session boundary falling under a live latch -------------------------------------------
	{
		Scene s{"session_change_mid_latch", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(25));
		s.steps.push_back(rollout().sess(true, true, kSessionB).landed(true).head(0.1f).times(35));
		scenes.push_back(s);
	}

	// --- the operator taking the yaw axis, then giving it back --------------------------------------
	{
		Scene s{"manual_override_cycle", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).manual(true).times(40));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(30));
		scenes.push_back(s);
	}

	// --- a consumer reading more slowly than the arbiter publishes -----------------------------------
	{
		Scene s{"slow_consumer_missed_reads", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).fresh(false).beat(7).times(80));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(30));
		scenes.push_back(s);
	}

	// --- a consumer that has stopped ------------------------------------------------------------------
	// The reset is held while the hold is affordable and then has to stop being held; both the hold and
	// the bound are decisions the baseline already made and the trace has to keep.
	{
		Scene s{"consumer_stall_send_cap", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).fresh(false).beat(0).times(200));
		s.steps.push_back(rollout().landed(true).head(0.1f).beat(1).times(40));
		scenes.push_back(s);
	}

	// --- a stop dwell interrupted by a speed sample that goes invalid ---------------------------------
	{
		Scene s{"stop_dwell_paused_by_invalid_speed", {}};
		s.steps.push_back(rollout().landed(true).head(0.0f).spd(true, 0.1f).times(100));
		s.steps.push_back(rollout().landed(true).head(0.0f).spd(false, 0.1f).times(60));
		s.steps.push_back(rollout().landed(true).head(0.0f).spd(true, 0.1f).times(200));
		scenes.push_back(s);
	}

	// --- a stop dwell that completes -------------------------------------------------------------------
	{
		Scene s{"stop_dwell_completed", {}};
		s.steps.push_back(rollout().landed(true).head(0.05f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.0f).spd(true, 0.0f).times(250));
		scenes.push_back(s);
	}

	// --- the four publish sites ------------------------------------------------------------------------
	// The gate that decides which cycles the arbiter's content can reach the wheel at all is the seam
	// between the rollout window and the controllers, so each of the four values is driven through the
	// same release sequence.
	for (int i = 0; i < 4; ++i) {
		const WheelPublisher publisher = static_cast<WheelPublisher>(i);
		Scene s{i == 0 ? "publisher_none" : i == 1 ? "publisher_takeoff"
			 : i == 2 ? "publisher_landing" : "publisher_elsewhere", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).pub(publisher).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).fresh(false).pub(publisher).times(60));
		s.steps.push_back(rollout().landed(true).head(0.1f).pub(publisher).times(20));
		scenes.push_back(s);
	}

	// --- a mode handoff and a disarm --------------------------------------------------------------------
	{
		Scene s{"mode_handoff", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).auto_en(false).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).armed(false).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		scenes.push_back(s);
	}

	// --- a module rebuild in the middle of a rollout ------------------------------------------------------
	// The arbiter is a value in the mode manager; a rebuild is a fresh `State` appearing with no memory
	// of the rollout so far. The trace records the first cycles from that state.
	{
		Scene s{"module_rebuild_mid_rollout", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).fresh(false).times(40));
		s.steps.push_back(rollout().rebuild_here().landed(true).head(0.1f).times(1));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		scenes.push_back(s);
	}

	// --- the runway-control topic going stale ------------------------------------------------------------
	{
		Scene s{"runway_topic_goes_stale", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).head(0.1f).fresh(false).stall_pub(true).times(80));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		scenes.push_back(s);
	}

	// --- an inference error, then the request expiring ---------------------------------------------------
	{
		Scene s{"inference_error_then_expiry", {}};
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		s.steps.push_back(rollout().landed(true).valid(false).fresh(false).times(40));
		s.steps.push_back(rollout().landed(true).head(0.1f).recv(false).fresh(false).valid(false)
				  .ematch(false).times(40));
		s.steps.push_back(rollout().landed(true).head(0.1f).times(20));
		scenes.push_back(s);
	}

	return scenes;
}

// The canonical trace line. Field names are spelled out rather than positional so that a change to
// the order is a diff a reader can read, and every value is printed through a formatter that cannot
// vary between the two builds.
void printCycle(std::FILE *out, const char *scene, uint32_t cycle, uint64_t now_us,
		const Verdict &v, const State &state)
{
	std::fprintf(out, "CYCLE %s %u %" PRIu64 " reason=%u/%s owner=%s", scene, cycle, now_us,
		     static_cast<unsigned>(v.reason), Phase5Rollout::reasonToken(v.reason),
		     Phase5Rollout::ownerToken(v.owner));

	std::fprintf(out, " sa=%d auth=%d we=%d wn=%d wh=", v.session_active ? 1 : 0,
		     v.authoritative ? 1 : 0, v.wheel_enabled ? 1 : 0, v.wheel_neutral ? 1 : 0);
	printFloat(out, v.wheel_heading_rad);

	std::fprintf(out, " va=%d nri=%d rp=%d cs=%d cu=%d cf=%d nfs=%u al=%d sea=%d dd=%d dr=%d sde=%" PRIu64,
		     v.vision_authority ? 1 : 0, v.neutral_reset_issued ? 1 : 0, v.reset_pending ? 1 : 0,
		     v.cleanup_suspended ? 1 : 0, v.cache_unconfirmed ? 1 : 0, v.cleanup_fault ? 1 : 0,
		     static_cast<unsigned>(v.neutral_frames_sent), v.alarm ? 1 : 0,
		     v.stop_evidence_alarm ? 1 : 0, v.defer_disarm ? 1 : 0, v.disarm_ready ? 1 : 0,
		     v.stop_dwell_elapsed_us);

	std::fprintf(out,
		     " | sk=%" PRIu64 " lv=%d no=%d rp=%d rsu=%" PRIu64 " rau=%" PRIu64
		     " rak=%u ral=%d osu=%" PRIu64 " rf=%u cfl=%d shu=%" PRIu64
		     " eus=%d da=%d dsu=%" PRIu64 " rc=%u lr=%u",
		     state.session_key, state.latched_vision ? 1 : 0, state.neutral_owed ? 1 : 0,
		     state.reset_pending ? 1 : 0, state.reset_started_us, state.reset_ack_us,
		     static_cast<unsigned>(state.reset_acks), state.reset_alarm ? 1 : 0,
		     state.obligation_started_us, static_cast<unsigned>(state.reset_frames),
		     state.cleanup_fault ? 1 : 0, state.stale_heartbeat_us,
		     state.evidence_usable_seen ? 1 : 0, state.dwell_active ? 1 : 0,
		     state.dwell_start_us, static_cast<unsigned>(state.reset_cycles),
		     static_cast<unsigned>(state.last_reason));

	// The publish gate, for every publisher, on this cycle's verdict. It is the last thing between the
	// arbiter and the wheel, so a difference that changed nothing else would still show here.
	std::fprintf(out, " | gate=");

	for (int p = 0; p < 4; ++p) {
		const WheelPublisher publisher = static_cast<WheelPublisher>(p);
		std::fprintf(out, "%d", Phase5Rollout::wheelPublishAllowed(v, publisher) ? 1 : 0);
	}

	std::fprintf(out, " owns=");

	for (int p = 0; p < 4; ++p) {
		const WheelPublisher publisher = static_cast<WheelPublisher>(p);
		std::fprintf(out, "%d", Phase5Rollout::arbiterOwnsWheelContent(v, publisher) ? 1 : 0);
	}

	std::fprintf(out, "\n");
}

// Run the whole battery once. `rebuilds` is a flag the scenes read to place a fresh `State` where the
// scenario asks for one; it is always true, and naming it keeps the rebuild honest about what it is.
void emitBattery(std::FILE *out, int run)
{
	const std::vector<Scene> scenes = buildScenes();

	// A cross-check inside the harness: the gate must never allow a publish of content the arbiter has
	// disowned, because a publisher carrying a verdict the arbiter withdrew is exactly the second
	// writer the single-publisher rule exists to prevent. The converse is deliberately *not* required
	// -- the landing controllers apply the verdict into a frame of their own, so the arbiter owning the
	// content and the arbiter being the one to publish are two different questions.
	bool gate_consistent = true;

	for (const Scene &scene : scenes) {
		// A fresh `State` per scene: scenarios are rollouts, and a rollout that inherited another's
		// latch would be testing a sequence nobody can produce.
		State state{};
		uint64_t now_us = kStartUs;
		uint64_t beat_us = 0;
		uint64_t last_pub_us = 0;
		uint32_t cycle = 0;

		std::fprintf(out, "SCENE %s run=%d\n", scene.name, run);

		for (const Step &step : scene.steps) {
			for (uint16_t repeat = 0; repeat < step.repeats; ++repeat) {
				if (step.beat_every != 0 && (cycle % step.beat_every) == 0) {
					beat_us = now_us;
				}

				if (step.rebuild_state) {
					state = State{};
					cycle = 0;
				}

				Inputs in = step.in;
				in.wheel_consumer_heartbeat_us = beat_us;

				if (!step.pub_stall) {
					last_pub_us = now_us;
				}

				in.last_wheel_publish_us = last_pub_us;
				// This cycle's horizontal speed is this cycle's measurement. Stamped every cycle --
				// including the ones whose `spd` set `speed_valid` false -- because an estimator that
				// has a sample says when it was taken whatever it says about the number, and because
				// validity is decided by `speed_valid`, not by the stamp: a scene that declares its
				// speed invalid stays invalid here.
				stampSpeedSampleUs(in, now_us);

				const Verdict verdict = Phase5Rollout::evaluate(in, now_us, state);

				for (int p = 0; p < 4; ++p) {
					const WheelPublisher publisher = static_cast<WheelPublisher>(p);

					if (Phase5Rollout::wheelPublishAllowed(verdict, publisher)
					    && !Phase5Rollout::arbiterOwnsWheelContent(verdict, publisher)) {
						gate_consistent = false;
					}
				}

				printCycle(out, scene.name, cycle, now_us, verdict, state);

				now_us += step.dt_us;
				cycle++;
			}
		}

		std::fprintf(out, "SCENE_END %s run=%d\n", scene.name, run);
	}

	if (run == 1) {
		check("publish_gate_never_allows_disowned_content", gate_consistent);
	}
}

void emitConstants(std::FILE *out)
{
	// The thresholds the trace is taken under, printed so the driver can check them against the
	// header and against each other rather than trusting this file's idea of them.
	std::fprintf(out, "VALUE kStopSpeedM_s ");
	printFloat(out, Phase5Rollout::kStopSpeedM_s);
	std::fprintf(out, "\n");

	std::fprintf(out, "VALUE kDefaultStopDwellUs %" PRIu64 "\n", Phase5Rollout::kDefaultStopDwellUs);
	std::fprintf(out, "VALUE kMaxStopDwellUs %" PRIu64 "\n", Phase5Rollout::kMaxStopDwellUs);

	std::fprintf(out, "VALUE kHeadingLimit_rad ");
	printFloat(out, Phase5Rollout::kHeadingLimit_rad);
	std::fprintf(out, "\n");

	std::fprintf(out, "VALUE kResetAcksNeeded %u\n", static_cast<unsigned>(Phase5Rollout::kResetAcksNeeded));
	std::fprintf(out, "VALUE kMaxNeutralFrames %u\n", static_cast<unsigned>(Phase5Rollout::kMaxNeutralFrames));
	std::fprintf(out, "VALUE kMaxNeutralWindowUs %" PRIu64 "\n", Phase5Rollout::kMaxNeutralWindowUs);
	std::fprintf(out, "VALUE kRunwayControlFreshnessUs %" PRIu64 "\n", Phase5Rollout::kRunwayControlFreshnessUs);
	std::fprintf(out, "VALUE kStatusProtocolVersion %u\n", static_cast<unsigned>(Phase5Rollout::kStatusProtocolVersion));
	std::fprintf(out, "VALUE kStatusMaxAgeUs %" PRIu64 "\n", Phase5Rollout::kStatusMaxAgeUs);
}

void emitClampProbes(std::FILE *out)
{
	// Both stop-criterion bounds are monotone: a parameter may make the criterion stricter and never
	// looser. Printed as values so the driver compares the two builds' answers, and checked here for
	// the direction, which is the part that must not depend on which build is running.
	const uint64_t dwells[] = {0, 1, 1'000'000, Phase5Rollout::kDefaultStopDwellUs,
				   Phase5Rollout::kMaxStopDwellUs, Phase5Rollout::kMaxStopDwellUs + 1,
				   0xffffffffffffffffull};
	const float speeds[] = {0.f, 0.05f, Phase5Rollout::kStopSpeedM_s, 0.5f, 5.f, 100.f};

	bool dwell_monotone = true;
	bool speed_monotone = true;

	for (uint64_t requested : dwells) {
		const uint64_t bound = Phase5Rollout::stopDwellBound(requested);
		std::fprintf(out, "CLAMP dwell %" PRIu64 " %" PRIu64 "\n", requested, bound);

		// The bound is the request when the request is inside the plan's own window, and the plan's
		// value otherwise -- never something shorter than the plan requires and never something longer
		// than the window is allowed to run.
		const bool in_window = requested >= Phase5Rollout::kDefaultStopDwellUs
				       && requested <= Phase5Rollout::kMaxStopDwellUs;

		if (bound != (in_window ? requested : Phase5Rollout::kDefaultStopDwellUs)
		    || bound < Phase5Rollout::kDefaultStopDwellUs
		    || bound > Phase5Rollout::kMaxStopDwellUs) {
			dwell_monotone = false;
		}
	}

	for (float requested : speeds) {
		const float bound = Phase5Rollout::stopSpeedBound(requested);
		std::fprintf(out, "CLAMP speed ");
		printFloat(out, requested);
		std::fprintf(out, " ");
		printFloat(out, bound);
		std::fprintf(out, "\n");

		// A threshold the vehicle could exceed without the dwell noticing is the failure this bound
		// prevents, so the answer is never above the plan's own -- and never non-finite or
		// non-positive, either of which would make the comparison never true and hide the criterion.
		if (!std::isfinite(bound) || bound <= 0.f || bound > Phase5Rollout::kStopSpeedM_s) {
			speed_monotone = false;
		}
	}

	check("dwell_bound_cannot_be_loosened", dwell_monotone);
	check("speed_bound_cannot_be_loosened", speed_monotone);
}

void emitDisarmProbes(std::FILE *out)
{
	// `deferLandingDisarm` suppresses a safety behaviour, so every way of not knowing has to answer no.
	// The matrix sweeps the four ways a request can be unaccountable and the one way it is not.
	constexpr uint64_t kNow = 10'000'000;

	struct Row {
		bool received;
		uint16_t version;
		uint64_t age_us;
		bool session_active;
		bool disarm_ready;
		bool defer_disarm;
	};

	const Row rows[] = {
		{false, Phase5Rollout::kStatusProtocolVersion, 0, true, false, true},
		{true, static_cast<uint16_t>(Phase5Rollout::kStatusProtocolVersion + 1), 0, true, false, true},
		{true, Phase5Rollout::kStatusProtocolVersion, Phase5Rollout::kStatusMaxAgeUs + 1, true, false, true},
		{true, Phase5Rollout::kStatusProtocolVersion, 0, false, false, true},
		{true, Phase5Rollout::kStatusProtocolVersion, 0, true, true, true},
		{true, Phase5Rollout::kStatusProtocolVersion, 0, true, false, false},
	};

	bool fails_closed = true;

	for (const Row &row : rows) {
		Phase5Rollout::StatusView view{};
		view.received = row.received;
		view.timestamp = kNow - row.age_us;
		view.protocol_version = row.version;
		view.session_active = row.session_active;
		view.disarm_ready = row.disarm_ready;
		view.defer_disarm = row.defer_disarm;

		const bool answer = Phase5Rollout::deferLandingDisarm(view, kNow);

		std::fprintf(out, "DISARM received=%d version=%u age=%" PRIu64 " session=%d ready=%d defer=%d => %d\n",
			     row.received ? 1 : 0, static_cast<unsigned>(row.version), row.age_us,
			     row.session_active ? 1 : 0, row.disarm_ready ? 1 : 0, row.defer_disarm ? 1 : 0,
			     answer ? 1 : 0);

		// The want is the row's own `defer_disarm` only when the request is fully accountable; every
		// other row must be false whatever the request asked for.
		const bool accountable = row.received
					 && row.version == Phase5Rollout::kStatusProtocolVersion
					 && row.age_us <= Phase5Rollout::kStatusMaxAgeUs
					 && row.session_active && !row.disarm_ready;

		if (answer != (accountable && row.defer_disarm)) {
			fails_closed = false;
		}
	}

	// A timestamp from the future is not freshness: it means two clocks, and no age can be inferred.
	Phase5Rollout::StatusView future{};
	future.received = true;
	future.timestamp = kNow + 1;
	future.protocol_version = Phase5Rollout::kStatusProtocolVersion;
	future.session_active = true;
	future.defer_disarm = true;

	const bool future_answer = Phase5Rollout::deferLandingDisarm(future, kNow);
	std::fprintf(out, "DISARM future_clock => %d\n", future_answer ? 1 : 0);

	check("disarm_deferral_fails_closed", fails_closed && !future_answer);
}

} // namespace

int main()
{
	std::fprintf(stdout, "PHASE5_PHASE3_DIFFERENTIAL v1\n");

	emitConstants(stdout);
	emitClampProbes(stdout);
	emitDisarmProbes(stdout);

	// The battery is emitted twice, so the driver can require the two runs to agree before it
	// compares anything across builds. A trace that differs between two runs of one binary would make
	// a cross-build match meaningless, so that has to be ruled out first rather than assumed.
	emitBattery(stdout, 1);
	emitBattery(stdout, 2);

	std::fprintf(stdout, "SUMMARY checks=%d failures=%d\n", g_checks, g_failures);

	return g_failures == 0 ? 0 : 1;
}
