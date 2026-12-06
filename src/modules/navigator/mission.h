/****************************************************************************
 *
 *   Copyright (c) 2013-2018 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/
/**
 * @file mission.h
 *
 * Mission mode class that handles everything related to executing a mission.
 * This class gets included as one of the 'modes' in the Navigator, along with other
 * modes like RTL, Loiter, etc.
 *
 * @author Julian Oes <julian@oes.ch>
 * @author Thomas Gubler <thomasgubler@gmail.com>
 * @author Anton Babushkin <anton.babushkin@me.com>
 * @author Ban Siesta <bansiesta@gmail.com>
 * @author Lorenz Meier <lorenz@px4.io>
 */

#pragma once

#include <cstdint>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/phase5_landing_fault.h>
#include <uORB/topics/phase5_landing_target.h>
#include <uORB/topics/phase5_session_record.h>
#include <uORB/topics/position_controller_landing_status.h>
#include <uORB/topics/vehicle_command_ack.h>

#include <runway_takeoff/Phase5LandingFault.h>
#include <runway_takeoff/Phase5LandingPlan.h>

#include "mission_base.h"
#include "navigation.h"

class Navigator;

class Mission : public MissionBase
{
public:
	Mission(Navigator *navigator);
	~Mission() = default;

	virtual void on_inactive() override;
	virtual void on_activation() override;
	virtual void on_active() override;

	bool set_current_mission_index(uint16_t index);

	uint16_t get_land_start_index() const { return _mission.land_start_index; }
	bool get_land_start_available() const { return hasMissionLandStart(); }


private:

	bool setNextMissionItem() override;

	/**
	 * Returns true if we need to move to waypoint location after vtol takeoff
	 */
	bool do_need_move_to_takeoff();

	/**
	 * Calculate takeoff height for mission item considering ground clearance
	 */
	float calculate_takeoff_altitude(struct mission_item_s *mission_item);

	/**
	 * Save current mission state to dataman
	 */
	void save_mission_state();

	void setActiveMissionItems() override;

	void handleTakeoff(WorkItemType &new_work_item_type, mission_item_s next_mission_items[], size_t &num_found_items);

	void handleVtolTransition(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
				  size_t &num_found_items);

	bool _need_mission_save{false};

	// --- Phase 5 landing geometry ---------------------------------------------------------------
	//
	// The one production caller of `LandingGeometry::derive()` and the one production caller of
	// `Phase5MissionOverlay::apply()`. `updatePhase5LandingPlan()` builds the plan from the accepted
	// session record, the uploaded loiter/LAND pair and the declared scenario; the overlay is applied
	// to the working copies of those two mission items in `setActiveMissionItems()`, before they are
	// converted into position setpoints. Nothing else in the tree derives a landing plan or rewrites
	// a landing target.

	/** Derive the effective landing geometry, lock it, and publish it. Called every cycle. */
	void updatePhase5LandingPlan(uint64_t now);

	/** Read the operator's declared runway, clearance and limit inputs from parameters. */
	void readPhase5Declarations(runwaytakeoff::Phase5LandingPlan::Declared &declared) const;

	/** Read one mission item out of the dataman store by index. False when it is not there. */
	bool loadMissionItemForPhase5(int32_t index, runwaytakeoff::Phase5LandingPlan::Item &item);

	/**
	 * What the mission-item boundary did with the uploaded landing pattern this cycle.
	 *
	 * The three cases are answered by `Phase5LandingPlan::uploadedLandingPatternBlocked()` plus the
	 * plan's own validity, so the caller is not re-deciding anything -- it is routing on one decision
	 * made once.
	 */
	enum class Phase5PatternOutcome {
		/** There is nothing to withhold: the feature is off, or no landing pattern was uploaded. */
		kFlyUploadUnchanged,
		/** The effective targets were written into the working copies of the two items. */
		kApplied,
		/** Initial ground alignment only; withhold all unvalidated lookahead items. */
		kPrepareTakeoff,
		/** Await the actual Arm publication, with all position setpoints withheld. */
		kWaitForTakeoffSession,
		/** Opted in, a landing pattern is uploaded, and the derivation refused it. */
		kRefused,
	};

	/**
	 * Rewrite the working copies of the uploaded LOITER_TO_ALT and LAND items to the effective
	 * targets, immediately before they become position setpoints. The stored mission is not
	 * reachable from here: only the copies about to be converted are touched, and only the two
	 * positions the geometry owns.
	 *
	 * The returned outcome is what tells the caller whether converting the item is still allowed.
	 * Rewriting nothing and refusing are different answers and must not be collapsed: the first is a
	 * mission flown as uploaded, the second is a landing the vehicle must not fly at all.
	 */
	Phase5PatternOutcome applyPhase5LandingOverlay(int32_t current_index, mission_item_s &current_item,
			const int32_t next_mission_items_index[], mission_item_s next_mission_items[],
			size_t num_found_items);

	/**
	 * Hold the vehicle where it is and end the mission, on a landing geometry that refused.
	 *
	 * The one implementation of what a refusal does to the position setpoint, shared by every branch
	 * of `setActiveMissionItems()` that is about to convert an uploaded landing item into a setpoint.
	 * A branch that converted the item instead would be flying the uploaded landing target on the
	 * strength of a plan that refused it, so the branches that can reach a landing item must agree on
	 * this, and only one of them may decide it.
	 *
	 * `setEndOfMissionItems()` takes the hold's coordinate from whatever setpoint is already being
	 * carried and prefers it when it is a loiter or a position. On this path that carried setpoint is
	 * the refused pattern's own loiter centre -- a refusal is reached precisely because nothing
	 * rewrote the items -- so it is withdrawn first, which makes the end-of-mission path fall back to
	 * the vehicle's own position, a coordinate that owes nothing to the refused upload.
	 */
	void holdRefusedPhase5Landing();

	/** Publish the plan on `phase5_landing_target` for the operator and the release gate. */
	void publishPhase5LandingTarget(uint64_t now);

	// --- Phase 5 landing faults ------------------------------------------------------------------
	//
	// The half of Phase 5 that answers a geometry that stops being usable *after* release. The release
	// gate and the mission-item boundary above both read a verdict and refuse to act on a bad one;
	// neither of them does anything about a vehicle that is already flying when the attestation behind
	// the accepted geometry goes away. `Phase5LandingFault` decides what that vehicle does, one branch
	// per place it can be, and this is its only caller.
	//
	// The two paths are disjoint by construction, which is what keeps this from fighting the refusal
	// path: a fault requires `accepted_ever`, which requires the plan lock, which is only dropped when
	// the armed session or the uploaded mission changes. So a fault can only be raised while the
	// locked plan is still valid, and `uploadedLandingPatternBlocked()` is false for a valid plan --
	// the boundary never refuses on a cycle where this policy is commanding.

	/** Evaluate the fault policy for this cycle, act on it, and publish it. */
	void updatePhase5LandingFault(uint64_t now);

	/** Which fault branch the vehicle is in. `None` means the policy has nothing in scope. */
	runwaytakeoff::Phase5LandingFault::Phase phase5LandingPhase(uint64_t now);

	/**
	 * Armed, and being flown by the mission the accepted geometry belongs to. A session record that
	 * goes invalid because this stopped being true is the operator, not a lost landing target.
	 */
	bool phase5InApprovedChain();

	/**
	 * Whether the command the open attempt is waiting on was observed to take effect. This is the
	 * observation the whole watchdog exists for: without it a published command is a request, not
	 * an outcome.
	 */
	bool phase5FaultTransitionProven(uint64_t now);

	/** The bound on the abort-transition wait, in microseconds. Zero when `P5G_ABRT_WDOG` is unresolved. */
	uint64_t phase5AbortWatchdogUs();

	/**
	 * Publish the command the verdict asks for, and record what has to be observed for it to count as
	 * done. Nothing here waits: the command is a request, and the wait is the caller's next cycles.
	 */
	void issuePhase5FaultCommand(const runwaytakeoff::Phase5LandingFault::Verdict &verdict, uint64_t now);

	/** Drain `vehicle_command_ack` for an answer to the command this policy issued, if one is open. */
	void pollPhase5FaultCommandAck();

	/** Read one raw mission item out of the dataman store by index. False when it is not there. */
	bool loadMissionItemByIndex(int32_t index, mission_item_s &item);

	/** Publish the fault verdict on `phase5_landing_fault`. */
	void publishPhase5LandingFault(uint64_t now);

	uORB::Subscription _phase5_landing_status_sub{ORB_ID(position_controller_landing_status)};
	uORB::Subscription _phase5_command_ack_sub{ORB_ID(vehicle_command_ack)};
	uORB::Publication<phase5_landing_fault_s> _phase5_landing_fault_pub{ORB_ID(phase5_landing_fault)};

	/**
	 * The latch the policy reads: a validated geometry was accepted for the flight this fault would
	 * belong to. Held separately from `_phase5_plan_locked` because it survives the plan: the lock is
	 * what makes the geometry usable, and this is what says there was one to lose.
	 *
	 * It is cleared together with the plan, on the boundary where a changed flight identity means the
	 * next flight is being set up rather than the current one losing its geometry: an identity that
	 * moves while the aircraft is off the ground is the loss the policy exists to answer, so the latch
	 * is kept for it and the verdict reports a geometry that was accepted and can no longer be used.
	 * See `updatePhase5LandingPlan()`.
	 */
	bool _phase5_accepted_ever{false};

	runwaytakeoff::Phase5LandingFault::State _phase5_fault_state{};

	/**
	 * The last verdict, kept so a cycle that does not evaluate -- the vehicle has left the auto chain,
	 * which is the operator taking over and not a fault to answer -- still publishes what was decided
	 * rather than going silent. Silence on this topic is indistinguishable from "no fault".
	 */
	runwaytakeoff::Phase5LandingFault::Verdict _phase5_fault_verdict{};

	/** The command the open attempt is waiting on, and the identity a matching ack has to carry. */
	uint8_t _phase5_fault_command{0};
	uint64_t _phase5_fault_command_started_us{0};
	uint8_t _phase5_fault_command_count{0};
	bool _phase5_fault_ack_received{false};
	bool _phase5_fault_ack_accepted{false};

	/** Edge trigger for the operator alarm, so a latched fault does not log every cycle. */
	bool _phase5_fault_alarm_sent{false};
	uint8_t _phase5_fault_alarm_severity{0};

	/**
	 * The datum the last hold was computed from: the altitude pair reported on the status for
	 * inspection, and the horizontal coordinate the hold was commanded at, which is what the
	 * transition proof compares the installed loiter's centre against. Kept alongside the altitudes
	 * rather than re-read from the subscription, so a hold is only ever confirmed against the place
	 * the command actually asked for.
	 */
	float _phase5_fault_hold_altitude_m{NAN};
	float _phase5_fault_land_altitude_m{NAN};
	bool _phase5_fault_hold_datum_available{false};
	double _phase5_fault_hold_lat_deg{NAN};
	double _phase5_fault_hold_lon_deg{NAN};

	uORB::SubscriptionData<phase5_session_record_s> _phase5_session_record_sub{ORB_ID(phase5_session_record)};
	uORB::Publication<phase5_landing_target_s> _phase5_landing_target_pub{ORB_ID(phase5_landing_target)};

	runwaytakeoff::Phase5LandingPlan::Plan _phase5_plan{};

	/**
	 * True once a plan has been accepted for the current armed session and uploaded mission.
	 *
	 * The lock is what keeps a plan usable for the whole flight: the captures it was derived from
	 * are only fresh for `Limits::input_ttl_us` after the handoff, so re-deriving in flight would
	 * refuse a geometry that was already validated on the ground and already released. It is cleared
	 * when the armed session or the uploaded mission changes on the ground, because then the plan
	 * describes a different flight that is about to be released. An identity that changes in the air
	 * is not that: it is this flight losing the geometry it was released on, so the lock is kept and
	 * the loss is answered by the fault policy instead of being derived away.
	 */
	bool _phase5_waiting_takeoff_session{false};
	uint64_t _phase5_takeoff_session_wait_started{0};
	bool _phase5_plan_locked{false};
	uint64_t _phase5_plan_armed_session_id{0};
	uint32_t _phase5_plan_mission_id{0};

	/**
	 * The record identity the plan was derived under, frozen with the plan so the published status
	 * keeps reporting the session an accepted plan belongs to even after the live record has moved
	 * on or been closed.
	 */
	uint64_t _phase5_plan_boot_nonce{0};
	uint64_t _phase5_plan_handoff_timestamp{0};

	/** True once a plan has been published at all, so the release gate can tell "no plan" from "refused". */
	bool _phase5_plan_published{false};
};
