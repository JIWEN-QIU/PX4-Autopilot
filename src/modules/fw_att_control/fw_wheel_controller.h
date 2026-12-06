/****************************************************************************
 *
 *   Copyright (c) 2020-2023 PX4 Development Team. All rights reserved.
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
 * @file fw_wheel_controller.h
 * Definition of a simple wheel controller.
 */
#ifndef FW_WHEEL_CONTROLLER_H
#define FW_WHEEL_CONTROLLER_H

class WheelController
{
public:
	WheelController() = default;
	~WheelController() = default;

	/**
	 * @brief Calculates wheel body rate setpoint.
	 *
	 * @param yaw_setpoint yaw setpoint [rad]
	 * @param yaw estimated yaw [rad]
	 * @return Wheel body rate setpoint [rad/s]
	 */
	float control_attitude(float yaw_setpoint, float yaw);

	float control_bodyrate(float dt, float body_z_rate, float groundspeed, float groundspeed_scaler);

	void set_time_constant(float time_constant) { _tc = time_constant; }
	void set_k_p(float k_p) { _k_p = k_p; }
	void set_k_i(float k_i) { _k_i = k_i; }
	void set_k_ff(float k_ff) { _k_ff = k_ff; }
	void set_integrator_max(float max) { _integrator_max = max; }
	void set_max_rate(float max_rate) { _max_rate = max_rate; }

	void reset_integrator() { _integrator = 0.f; }

	/**
	 * @brief Clear the state a Phase 5 heading ownership left in this controller.
	 *
	 * Restores the three fields a reserved heading can leave non-neutral -- the last output, the
	 * integrator and the body-rate setpoint -- to zero, and nothing else. It is deliberately not a
	 * generalisation of `reset_integrator()` and it does not replace it: the neutral branch of the
	 * attitude controller keeps calling `reset_integrator()` exactly as it did, and the invalid-input
	 * branch of `control_bodyrate()` keeps returning the last output exactly as it did.
	 *
	 * It exists because both of those behave as designed and are therefore not sufficient here. A
	 * reserved heading survives a `NaN` heading publish, because the attitude controller only captures
	 * the current yaw when its cache is *already* non-finite; and a non-finite angular-rate input
	 * returns the last output rather than zero, so a wheel handed "no heading" can still be steering
	 * on a heading from an earlier flight. Clearing all three puts the controller into an explicitly
	 * defined neutral state, and that defined state is the only one in which handing the wheel back to
	 * native steering is sound.
	 *
	 * It is a stronger statement than "this controller has never run", and it is not the same one: the
	 * three fields below carry no declared starting value, so a controller that has never run holds
	 * whatever its storage happened to hold. The clear is defined; the absence of a run is not.
	 *
	 * Unconditional by construction: a clear that can be skipped is a clear that will be.
	 */
	void clear_phase5_owned_state()
	{
		_last_output = 0.f;
		_integrator = 0.f;
		_body_rate_setpoint = 0.f;
	}

private:
	float _tc;
	float _k_p;
	float _k_i;
	float _k_ff;
	float _integrator_max;
	float _max_rate;
	// These three are the state a heading ownership can leave behind: `clear_phase5_owned_state()`
	// above restores exactly these and nothing else. Nothing here declares a starting value for them,
	// so a controller this class has not run yet holds indeterminate values -- which is why the clear
	// exists, and why it is not a synonym for "never run".
	float _last_output;
	float _integrator;
	float _body_rate_setpoint;
};

#endif // FW_WHEEL_CONTROLLER_H
