/****************************************************************************
 *
 *   Copyright (c) 2013-2025 PX4 Development Team. All rights reserved.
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
 * NPFG period
 *
 * Period of NPFG control law.
 *
 * @unit s
 * @min 1.0
 * @max 100.0
 * @decimal 1
 * @increment 0.1
 * @group FW NPFG Control
 */
PARAM_DEFINE_FLOAT(NPFG_PERIOD, 10.0f);

/**
 * NPFG damping ratio
 *
 * Damping ratio of NPFG control law.
 *
 * @min 0.10
 * @max 1.00
 * @decimal 2
 * @increment 0.01
 * @group FW NPFG Control
 */
PARAM_DEFINE_FLOAT(NPFG_DAMPING, 0.7f);

/**
 * Enable automatic lower bound on the NPFG period
 *
 * Avoids limit cycling from a too aggressively tuned period/damping combination.
 * If false, also disables upper bound NPFG_PERIOD_UB.
 *
 * @boolean
 * @group FW NPFG Control
 */
PARAM_DEFINE_INT32(NPFG_LB_PERIOD, 1);

/**
 * Enable automatic upper bound on the NPFG period
 *
 * Adapts period to maintain track keeping in variable winds and path curvature.
 *
 * @boolean
 * @group FW NPFG Control
 */
PARAM_DEFINE_INT32(NPFG_UB_PERIOD, 1);

/**
 * Roll time constant
 *
 * Time constant of roll controller command / response, modeled as first order delay.
 * Used to determine lower period bound. Setting zero disables automatic period bounding.
 *
 * @unit s
 * @min 0.00
 * @max 2.00
 * @decimal 2
 * @increment 0.05
 * @group FW NPFG Control
 */
PARAM_DEFINE_FLOAT(NPFG_ROLL_TC, 0.5f);

/**
 * NPFG switch distance multiplier
 *
 * Multiplied by the track error boundary to determine when the aircraft switches
 * to the next waypoint and/or path segment. Should be less than 1.
 *
 * @min 0.1
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group FW NPFG Control
 */
PARAM_DEFINE_FLOAT(NPFG_SW_DST_MLT, 0.32f);

/**
 * Period safety factor
 *
 * Multiplied by period for conservative minimum period bounding (when period lower
 * bounding is enabled). 1.0 bounds at marginal stability.
 *
 * @min 1.0
 * @max 10.0
 * @decimal 1
 * @increment 0.1
 * @group FW NPFG Control
 */
PARAM_DEFINE_FLOAT(NPFG_PERIOD_SF, 1.5f);


/**
 * Minimum pitch angle setpoint
 *
 * Applies in any altitude controlled flight mode.
 *
 * @unit deg
 * @min -60.0
 * @max 0.0
 * @decimal 1
 * @increment 0.5
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_P_LIM_MIN, -30.0f);

/**
 * Maximum pitch angle setpoint
 *
 * Applies in any altitude controlled flight mode.
 *
 * @unit deg
 * @min 0.0
 * @max 80.0
 * @decimal 1
 * @increment 0.5
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_P_LIM_MAX, 30.0f);

/**
 * Maximum roll angle setpoint
 *
 * Applies in any altitude controlled flight mode.
 *
 * @unit deg
 * @min 35.0
 * @max 75.0
 * @decimal 1
 * @increment 0.5
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_R_LIM, 50.0f);

/**
 * Throttle limit max
 *
 * Applies in any altitude controlled flight mode.
 * Should be set accordingly to achieve FW_T_CLMB_MAX.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_THR_MAX, 1.0f);

/**
 * Throttle limit min
 *
 * Applies in any altitude controlled flight mode.
 * Usually set to 0 but can be increased to prevent the motor from stopping when
 * descending, which can increase achievable descent rates.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_THR_MIN, 0.0f);

/**
 * Idle throttle
 *
 * This is the minimum throttle while on the ground ("landed") in auto modes.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_THR_IDLE, 0.0f);

/**
 * Maximum landing slope angle
 *
 * Typically the desired landing slope angle when landing configuration (flaps, airspeed) is enabled.
 * Set this value within the vehicle's performance limits.
 *
 * @unit deg
 * @min 1.0
 * @max 45.0
 * @decimal 1
 * @increment 0.5
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_ANG, 5.0f);

/**
 * Minimum pitch during takeoff.
 *
 * @unit deg
 * @min -5.0
 * @max 80.0
 * @decimal 1
 * @increment 0.5
 * @group FW Auto Takeoff
 */
PARAM_DEFINE_FLOAT(FW_TKO_PITCH_MIN, 10.0f);

/**
 * Takeoff Airspeed
 *
 * The calibrated airspeed setpoint during the takeoff climbout.
 *
 * If set <= 0, FW_AIRSPD_MIN will be set by default.
 *
 * @unit m/s
 * @min -1.0
 * @decimal 1
 * @increment 0.1
 * @group FW Auto Takeoff
 */
PARAM_DEFINE_FLOAT(FW_TKO_AIRSPD, -1.0f);

/**
 * Landing flare altitude (relative to landing altitude)
 *
 * NOTE: max(FW_LND_FLALT, FW_LND_FL_TIME * |z-velocity|) is taken as the flare altitude
 *
 * @unit m
 * @min 0.0
 * @decimal 1
 * @increment 0.5
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_FLALT, 0.5f);

/**
 * Use terrain estimation during landing.
 *
 * This is critical for detecting when to flare, and should be enabled if possible.
 *
 * If enabled and no measurement is found within a given timeout, the landing waypoint altitude will be used OR the landing
 * will be aborted, depending on the criteria set in FW_LND_ABORT.
 *
 * If disabled, FW_LND_ABORT terrain based criteria are ignored.
 *
 * @min 0
 * @max 2
 * @value 0 Disable the terrain estimate
 * @value 1 Use the terrain estimate to trigger the flare (only)
 * @value 2 Calculate landing glide slope relative to the terrain estimate
 * @group FW Auto Landing
 */
PARAM_DEFINE_INT32(FW_LND_USETER, 1);

/**
 * Early landing configuration deployment
 *
 * Allows to deploy the landing configuration (flaps, landing airspeed, etc.) already in
 * the loiter-down waypoint before the final approach.
 * Otherwise is enabled only in the final approach.
 *
 * @boolean
 *
 * @group FW Auto Landing
 */
PARAM_DEFINE_INT32(FW_LND_EARLYCFG, 0);

/**
 * Flare, minimum pitch
 *
 * Minimum pitch during landing flare.
 *
 * @unit deg
 * @min -5
 * @max 15.0
 * @decimal 1
 * @increment 0.5
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_FL_PMIN, 2.5f);

/**
 * Flare, maximum pitch
 *
 * Maximum pitch during landing flare.
 *
 * @unit deg
 * @min 0
 * @max 45.0
 * @decimal 1
 * @increment 0.5
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_FL_PMAX, 15.0f);

/**
 * Landing airspeed
 *
 * The calibrated airspeed setpoint during landing.
 *
 * If set <= 0, landing airspeed = FW_AIRSPD_MIN by default.
 *
 * @unit m/s
 * @min -1.0
 * @decimal 1
 * @increment 0.1
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_AIRSPD, -1.f);

/**
 * Altitude time constant factor for landing and low-height flight
 *
 * The TECS altitude time constant (FW_T_ALT_TC) is multiplied by this value.
 *
 * @unit
 * @min 0.2
 * @max 1.0
 * @decimal 1
 * @increment 0.1
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_THRTC_SC, 1.0f);

/**
 * Speed <--> Altitude weight
 *
 * Adjusts the amount of weighting that the pitch control
 * applies to speed vs height errors.
 * 0 -> control height only
 * 2 -> control speed only (gliders)
 *
 * @min 0.0
 * @max 2.0
 * @decimal 1
 * @increment 1.0
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_T_SPDWEIGHT, 1.0f);

/**
 * Custom stick configuration
 *
 * Applies in manual Position and Altitude flight modes.
 *
 * @min 0
 * @max 3
 * @bit 0 Alternative stick configuration (height rate on throttle stick, airspeed on pitch stick)
 * @bit 1 Enable airspeed setpoint via sticks in altitude and position flight mode
 * @group FW General
 */
PARAM_DEFINE_INT32(FW_POS_STK_CONF, 2);

/**
 * Default target climbrate.
 *
 * In auto modes: default climb rate output by controller to achieve altitude setpoints.
 * In manual modes: maximum climb rate setpoint.
 *
 * @unit m/s
 * @min 0.1
 * @decimal 2
 * @increment 0.01
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_T_CLMB_R_SP, 3.0f);

/**
 * Default target sinkrate.
 *
 * In auto modes: default sink rate output by controller to achieve altitude setpoints.
 * In manual modes: maximum sink rate setpoint.
 *
 * @unit m/s
 * @min 0.1
 * @decimal 2
 * @increment 0.01
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_T_SINK_R_SP, 2.0f);

/**
 * GPS failure loiter time
 *
 * The time the system should do open loop loiter and wait for GPS recovery
 * before it starts descending. Set to 0 to disable. Roll angle is set to FW_GPSF_R.
 * Does only apply for fixed-wing vehicles or VTOLs with NAV_FORCE_VT set to 0.
 *
 * @unit s
 * @min 0
 * @group FW General
 */
PARAM_DEFINE_INT32(FW_GPSF_LT, 30);

/**
 * GPS failure fixed roll angle
 *
 * Roll angle in GPS failure loiter mode.
 *
 * @unit deg
 * @min 0.0
 * @max 60.0
 * @decimal 1
 * @increment 0.5
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_GPSF_R, 15.0f);


/**
 * The aircraft's wing span (length from tip to tip).
 *
 * This is used for limiting the roll setpoint near the ground. (if multiple wings, take the longest span)
 *
 * @unit m
 * @min 0.1
 * @decimal 1
 * @increment 0.1
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_WING_SPAN, 3.0);

/**
 * Height (AGL) of the wings when the aircraft is on the ground.
 *
 * This is used to constrain a minimum altitude below which we keep wings level to avoid wing tip strike. It's safer
 * to give a slight margin here (> 0m)
 *
 * @unit m
 * @min 0.0
 * @decimal 1
 * @increment 1
 * @group FW General
 */
PARAM_DEFINE_FLOAT(FW_WING_HEIGHT, 0.5);

/**
 * Landing flare time
 *
 * Multiplied by the descent rate to calculate a dynamic altitude at which
 * to trigger the flare.
 *
 * NOTE: max(FW_LND_FLALT, FW_LND_FL_TIME * descent rate) is taken as the flare altitude
 *
 * @unit s
 * @min 0.1
 * @max 5.0
 * @decimal 1
 * @increment 0.1
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_FL_TIME, 1.0f);

/**
 * Landing touchdown time (since flare start)
 *
 * This is the time after the start of flaring that we expect the vehicle to touch the runway.
 * At this time, a 0.5s clamp down ramp will engage, constraining the pitch setpoint to RWTO_PSP.
 * If enabled, ensure that RWTO_PSP is configured appropriately for full gear contact on ground roll.
 *
 * Set to -1.0 to disable touchdown clamping. E.g. it may not be desirable to clamp on belly landings.
 *
 * The touchdown time will be constrained to be greater than or equal to the flare time (FW_LND_FL_TIME).
 *
 * @unit s
 * @min -1.0
 * @max 5.0
 * @decimal 1
 * @increment 0.1
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_TD_TIME, -1.0f);

/**
 * Landing flare sink rate
 *
 * TECS will attempt to control the aircraft to this sink rate via pitch angle (throttle killed during flare)
 *
 * @unit m/s
 * @min 0.0
 * @max 2
 * @decimal 2
 * @increment 0.1
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_FL_SINK, 0.25f);

/**
 * Maximum lateral position offset for the touchdown point
 *
 * @unit m
 * @min 0.0
 * @max 10.0
 * @decimal 1
 * @increment 1
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_LND_TD_OFF, 3.0);

/**
 * Landing touchdown nudging option.
 *
 * Approach angle nudging: shifts the touchdown point laterally while keeping the approach entrance point constant
 * Approach path nudging: shifts the touchdown point laterally along with the entire approach path
 *
 * This is useful for manually adjusting the landing point in real time when map or GNSS errors cause an offset from the
 * desired landing vector. Nudging is done with yaw stick, constrained to FW_LND_TD_OFF (in meters) and the direction is
 * relative to the vehicle heading (stick deflection to the right = land point moves to the right as seen by the vehicle).
 *
 * @min 0
 * @max 2
 * @value 0 Disable nudging
 * @value 1 Nudge approach angle
 * @value 2 Nudge approach path
 * @group FW Auto Landing
 */
PARAM_DEFINE_INT32(FW_LND_NUDGE, 2);

/**
 * Bit mask to set the automatic landing abort conditions.
 *
 * Terrain estimation:
 * bit 0: Abort if terrain is not found
 * bit 1: Abort if terrain times out (after a first successful measurement)
 *
 * The last estimate is always used as ground, whether the last valid measurement or the land waypoint, depending on the
 * selected abort criteria, until an abort condition is entered. If FW_LND_USETER == 0, these bits are ignored.
 *
 * TODO: Extend automatic abort conditions
 * e.g. glide slope tracking error (horizontal and vertical)
 *
 * @min 0
 * @max 3
 * @bit 0 Abort if terrain is not found (only applies to mission landings)
 * @bit 1 Abort if terrain times out (after a first successful measurement)
 * @group FW Auto Landing
 */
PARAM_DEFINE_INT32(FW_LND_ABORT, 3);

/**
 * Fixed-wing launch detection
 *
 * Enables automatic launch detection based on measured acceleration. Use for hand- or catapult-launched vehicles.
 * Not compatible with runway takeoff.
 *
 * @boolean
 * @group FW Auto Takeoff
 */
PARAM_DEFINE_INT32(FW_LAUN_DETCN_ON, 0);

/**
 * Control surface launch delay
 *
 * Locks control surfaces during pre-launch (armed) and until this time since launch has passed.
 * Only affects control surfaces that have corresponding flag set, and not active for runway takeoff.
 * Set to 0 to disable any surface locking after arming.
 *
 * @unit s
 * @min 0.0
 * @decimal 1
 * @increment 0.1
 * @group FW Auto Takeoff
 */
PARAM_DEFINE_FLOAT(FW_LAUN_CS_LK_DY, 0.f);

/**
 * Flaps setting during take-off
 *
 * Sets a fraction of full flaps during take-off.
 * Also applies to flaperons if enabled in the mixer/allocation.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group FW Auto Takeoff
 */
PARAM_DEFINE_FLOAT(FW_FLAPS_TO_SCL, 0.0f);

/**
 * Flaps setting during landing
 *
 * Sets a fraction of full flaps during landing.
 * Also applies to flaperons if enabled in the mixer/allocation.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_FLAPS_LND_SCL, 1.0f);

/**
 * Spoiler landing setting
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group FW Auto Landing
 */
PARAM_DEFINE_FLOAT(FW_SPOILERS_LND, 0.f);
/**
 * Enable the PX4-owned Phase 3 ground-alignment gate before runway takeoff.
 *
 * This local PX4 gate is the authorization authority. It defaults off and is
 * independent of an external Ground Alignment Request's authorization intent.
 *
 * @boolean
 * @group Runway Takeoff
 */
PARAM_DEFINE_INT32(G3_ALIGN_EN, 0);

/**
 * Maximum direct throttle while the PX4-owned ground-alignment state is active.
 *
 * WAIT and all aborted states command zero; native runway throttle starts only
 * after the state machine reaches THROTTLE_RAMP.
 *
 * @unit norm
 * @min 0.0
 * @max 0.3
 * @decimal 2
 * @increment 0.01
 * @group Runway Takeoff
 */
PARAM_DEFINE_FLOAT(G3_ALIGN_THR, 0.15f);

/**
 * Phase 3 ground-alignment heading tolerance.
 *
 * @unit deg
 * @min 0.1
 * @max 30.0
 * @decimal 1
 * @group Runway Takeoff
 */
PARAM_DEFINE_FLOAT(P3A_TOL, 5.0f);

/**
 * Phase 3 ground-alignment dwell time inside tolerance.
 *
 * @unit s
 * @min 0.01
 * @max 10.0
 * @decimal 2
 * @group Runway Takeoff
 */
PARAM_DEFINE_FLOAT(P3A_STB, 0.5f);

/**
 * Maximum ground speed allowed during Phase 3 alignment.
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @decimal 2
 * @group Runway Takeoff
 */
PARAM_DEFINE_FLOAT(P3A_GSPD, 2.0f);

/**
 * Enable Phase 5 landing-geometry validation and effective-target injection.
 *
 * When set, the navigator derives the effective loiter / tangent-exit / approach /
 * LAND geometry from the accepted Phase 5 session record and the uploaded
 * LOITER_TO_ALT -> LAND pair, rewrites the mission items the position setpoints
 * are made from to the effective ones, and publishes the result on
 * `phase5_landing_target`. While this is set the native takeoff is held at ground
 * release until a plan has been derived and accepted, and refused with an operator
 * alarm when it cannot be. Off means the uploaded mission is flown unchanged.
 *
 * @boolean
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_INT32(P5G_EN, 0);

/**
 * Declare the landing runway rectangle.
 *
 * Phase 5 checks the pre-Arm capture, the handoff capture and the nominal LAND
 * target for containment, and checks the rollout remaining beyond the LAND target.
 * Nothing in this repository is a machine-readable runway: the Gazebo runway is
 * visual-only geometry with no georeference. Until this is set with the parameters
 * below, the landing geometry is refused rather than guessed, and with P5G_EN set
 * the takeoff is held at ground release.
 *
 * The P5G_RWY_* values below are only read while this is set. Their zero defaults are not a
 * runway: a group that is declared but left at values that do not describe one is refused by the
 * same geometry checks, so a half-filled declaration cannot be flown either.
 *
 * @boolean
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_INT32(P5G_RWY_DECL, 0);

/**
 * Runway rectangle centre latitude.
 *
 * Scaled by 1e7, exactly as MAVLink carries a latitude, so the anchor keeps
 * centimetre resolution instead of the ~1 m a float parameter would give.
 *
 * @unit deg
 * @min -900000000
 * @max 900000000
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_INT32(P5G_RWY_LAT, 0);

/**
 * Runway rectangle centre longitude.
 *
 * Scaled by 1e7, as P5G_RWY_LAT is.
 *
 * @unit deg
 * @min -1800000000
 * @max 1800000000
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_INT32(P5G_RWY_LON, 0);

/**
 * True heading of the runway's +length direction.
 *
 * The direction the landing rollout runs in, which the declared approach heading is
 * checked against within P5G_RWY_HDG tolerance.
 *
 * @unit deg
 * @min 0.0
 * @max 360.0
 * @decimal 2
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_RWY_HDG, 0.0f);

/**
 * Runway length along P5G_RWY_HDG.
 *
 * @unit m
 * @min 0.0
 * @max 10000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_RWY_LEN, 0.0f);

/**
 * Runway width across P5G_RWY_HDG.
 *
 * @unit m
 * @min 0.0
 * @max 1000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_RWY_WID, 0.0f);

/**
 * Runway width kept clear on each side of the usable rectangle.
 *
 * @unit m
 * @min 0.0
 * @max 1000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_RWY_LMAR, 0.0f);

/**
 * Runway length kept clear at each end of the usable rectangle.
 *
 * @unit m
 * @min 0.0
 * @max 10000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_RWY_LOMAR, 0.0f);

/**
 * Runway length the landing rollout needs beyond the nominal LAND target.
 *
 * The rollout is the ground run after touchdown, so this is what has to remain
 * between the LAND target and the far end of the usable rectangle.
 *
 * @unit m
 * @min 0.0
 * @max 10000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_RWY_ROLL, 0.0f);

/**
 * Declare the terrain and obstacle clearance under the approach corridor.
 *
 * One high point is declared rather than a terrain model, because the repository
 * holds no terrain data and inventing a profile would be fabrication. An obstacle
 * under the corridor is simply a high point and is covered by the same number.
 *
 * The P5G_CLR_* values below are only read while this is set, as with P5G_RWY_DECL.
 *
 * @boolean
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_INT32(P5G_CLR_DECL, 0);

/**
 * Highest terrain or obstacle under the approach corridor.
 *
 * @unit m
 * @min -500.0
 * @max 9000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_CLR_ELEV, 0.0f);

/**
 * Corridor length excluded from the clearance check, measured back from the LAND target.
 *
 * The ground at the landing target is at runway elevation by definition, so a
 * corridor high point measured all the way to the target could never clear.
 *
 * @unit m
 * @min 0.0
 * @max 10000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_CLR_ZONE, 0.0f);

/**
 * Height the glide path must keep above the declared corridor high point.
 *
 * @unit m
 * @min 0.0
 * @max 1000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_CLR_REQ, 0.0f);

/**
 * Declare the scenario limits the landing geometry is checked against.
 *
 * The P5G_LIM_* values below are only read while this is set, as with P5G_RWY_DECL.
 *
 * @boolean
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_INT32(P5G_LIM_DECL, 0);

/**
 * Minimum along-track separation between the pre-Arm capture and the handoff.
 *
 * Below this the nominal LAND target is a coincidence at the handoff point rather
 * than a real projection of the pre-Arm position, and the derived target does not
 * carry the pre-Arm geometry.
 *
 * @unit m
 * @min 0.0
 * @max 100.0
 * @decimal 2
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_LIM_SEP, 0.0f);

/**
 * Longest approach the declared scenario can host, from the tangent exit to the LAND target.
 *
 * @unit m
 * @min 0.0
 * @max 100000.0
 * @decimal 1
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_LIM_APPR, 0.0f);

/**
 * Bounded wait for a landing-abort transition to be observed, after a Phase 5 fault.
 *
 * When the accepted landing geometry stops being usable in flight, the navigator commands a
 * native landing abort -- a reposition-hold before the LAND leg, a go-around on it -- and then
 * waits for the vehicle to actually perform it. This parameter is that wait. It bounds how long
 * a request that PX4 is not acting on is left before the bounded retry is spent and the fault is
 * reported as unconfirmed.
 *
 * **0 means unresolved, and 0 is the current default.** The value has to come from measured PX4
 * landing-abort transition latency in developmental SITL evidence, and no such measurement exists
 * for this airframe yet, so no number is asserted here. This is not "disabled": the command is
 * still issued exactly as it would be, and the bounded retry still happens on a rejection or a
 * timeout. What 0 removes is the ability to certify a transition by *elapsing*. A transition that
 * is never observed therefore stays reported as unobserved and operator-required on
 * `phase5_landing_fault` instead of being aged into an assumed one, which is the fail-closed
 * reading of an unmeasured bound.
 *
 * Set this only from a measurement: run a developmental SITL landing, fault the accepted geometry
 * into a go-around, and record the latency from the command to the landing-abort status and the
 * indefinite loiter. A value smaller than the real latency turns a working abort into a reported
 * failure; a value much larger delays the report without making anything safer.
 *
 * @unit s
 * @min 0.0
 * @max 60.0
 * @decimal 2
 * @group Phase 5 Landing Geometry
 */
PARAM_DEFINE_FLOAT(P5G_ABRT_WDOG, 0.0f);

/**
 * Enable Phase 5 landing rollout arbitration.
 *
 * With this set, the nose wheel after touchdown is arbitrated instead of being left to whatever
 * heading the wheel controller last cached. Fresh, valid Phase 3-style heading evidence is allowed
 * to steer the rollout; when it is absent, stale, or rejected, the cached heading is cleared with
 * one `wheel_steering_neutral` cycle and native PX4 rollout steering takes over. With this clear,
 * the landing controller publishes exactly what it published before Phase 5 existed.
 *
 * The scope is one accepted landing session: pre-landed cycles, unarmed cycles, manual modes and
 * a session that no longer attests the flight are all left to the native path. This parameter does
 * not enable any landing geometry, target, throttle or longitudinal behaviour.
 *
 * @boolean
 * @group Phase 5 Landing Rollout
 */
PARAM_DEFINE_INT32(P5R_EN, 0);

/**
 * Ground speed below which the rollout counts as stopped.
 *
 * The Phase 5 disarm approval requires PX4-estimated ground speed to stay below this value for
 * `P5R_STOP_DWELL` continuously. The comparison is against the estimator's own validity: a sample
 * the estimator marks invalid is not a slow sample, it is no sample, and it restarts the dwell.
 *
 * The parameter is monotone: it may only make the criterion stricter. The arbiter replaces any value
 * above 0.3 m/s, and any value that is unset, zero, negative or non-finite, with 0.3 m/s, so the
 * writable range below is wider than the range that has an effect. A threshold that could be raised
 * would report motion as a stop.
 *
 * @unit m/s
 * @min 0.05
 * @max 5.0
 * @decimal 2
 * @group Phase 5 Landing Rollout
 */
PARAM_DEFINE_FLOAT(P5R_STOP_SPD, 0.3f);

/**
 * Continuous time below `P5R_STOP_SPD` before the Phase 5 rollout approves a landing disarm.
 *
 * Every way of losing a valid settled sample restarts this dwell rather than pausing it: a stale
 * or invalid speed sample, a rise back above `P5R_STOP_SPD`, leaving the ground, and a session
 * change. The approval is withheld for at least this long, and Commander's own `COM_DISARM_LAND`
 * dwell then runs on top of it, so the vehicle is never disarmed earlier than this bound.
 *
 * Like `P5R_STOP_SPD` this parameter is monotone, in the other direction: it may only lengthen the
 * verification. A value below 3 s, or above 600 s, or unset, is replaced by 3 s, so the writable
 * range below is wider than the range that has an effect. A window that could be shortened would
 * approve a stop on less observation than the plan requires.
 *
 * @unit s
 * @min 0.0
 * @max 600.0
 * @decimal 2
 * @group Phase 5 Landing Rollout
 */
PARAM_DEFINE_FLOAT(P5R_STOP_DWELL, 3.0f);

/**
 * PX4 locked-line rollout tracking.
 *
 * Tracks the effective LAND point along the handoff heading.
 * Vision remains diagnostic only. Fresh landed flight identity is required.
 * @boolean
 * @group Phase 5 Landing Rollout
 */
PARAM_DEFINE_INT32(P5R_LINE_EN, 0);

/**
 * Speed-scaled ground line-guidance lookahead time.
 * @unit s
 * @min 1
 * @max 10
 * @decimal 1
 * @group Phase 5 Landing Rollout
 */
PARAM_DEFINE_FLOAT(P5R_LINE_T, 3.0f);

/**
 * Maximum heading correction relative to the locked rollout line.
 * @unit deg
 * @min 1
 * @max 15
 * @decimal 1
 * @group Phase 5 Landing Rollout
 */
PARAM_DEFINE_FLOAT(P5R_LINE_ANG, 10.0f);
