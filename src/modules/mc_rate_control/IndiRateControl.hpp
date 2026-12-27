// SPDX-License-Identifier: BSD-3-Clause
// Educational, diagonal, actuator-model INDI rate controller. SITL only.
#pragma once

#include <array>
#include <cmath>

class IndiRateControl
{
public:
	using Vec = std::array<float, 3>;

	bool configure(const Vec &effectiveness, const Vec &gain, float cutoff, float actuator_tau, float limit)
	{
		_valid = std::isfinite(cutoff) && cutoff >= 1.f && cutoff <= 30.f
			 && std::isfinite(actuator_tau) && actuator_tau >= 0.001f && actuator_tau <= 0.2f
			 && std::isfinite(limit) && limit > 0.f && limit <= 1.f;

		for (unsigned i = 0; i < 3; ++i) {
			_valid = _valid && std::isfinite(effectiveness[i]) && effectiveness[i] >= 1.f
				 && std::isfinite(gain[i]) && gain[i] > 0.f && gain[i] <= 30.f;
		}

		_g = effectiveness;
		_k = gain;
		_cutoff = cutoff;
		_tau = actuator_tau;
		_limit = limit;
		return _valid;
	}

	void reset(const Vec &command, const Vec &acceleration)
	{
		for (unsigned i = 0; i < 3; ++i) {
			_command[i] = clamp(std::isfinite(command[i]) ? command[i] : 0.f, -_limit, _limit);
			_actuator[i] = _command[i];
			_command_filtered[i] = _command[i];
			_accel_filtered[i] = std::isfinite(acceleration[i]) ? acceleration[i] : 0.f;
		}
	}

	bool update(const Vec &rates, const Vec &setpoint, const Vec &acceleration,
		    const Vec &unallocated, float dt, Vec &output)
	{
		if (!_valid || !std::isfinite(dt) || dt < 0.000125f || dt > 0.02f) { return false; }

		// Validate before modifying state: an invalid sample must not poison future outputs.
		for (unsigned i = 0; i < 3; ++i) {
			if (!std::isfinite(rates[i]) || !std::isfinite(setpoint[i])
			    || !std::isfinite(acceleration[i]) || !std::isfinite(unallocated[i])) { return false; }
		}

		const float motor_alpha = dt / (_tau + dt);
		const float filter_alpha = dt / (1.f / (6.283185307f * _cutoff) + dt);

		for (unsigned i = 0; i < 3; ++i) {
			// Approximate the achieved command, rather than integrating unattainable torque.
			const float achieved = clamp(_command[i] - unallocated[i], -_limit, _limit);
			_actuator[i] += motor_alpha * (achieved - _actuator[i]);
			_command_filtered[i] += filter_alpha * (_actuator[i] - _command_filtered[i]);
			_accel_filtered[i] += filter_alpha * (acceleration[i] - _accel_filtered[i]);
			const float desired_accel = _k[i] * (setpoint[i] - rates[i]);
			// u = filtered achieved u + G^-1 * (desired acceleration - measured acceleration).
			output[i] = clamp(_command_filtered[i] + (desired_accel - _accel_filtered[i]) / _g[i], -_limit, _limit);
		}

		_command = output;
		return true;
	}

private:
	static float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
	Vec _g{{100.f, 100.f, 15.f}};
	Vec _k{{8.f, 8.f, 4.f}};
	Vec _command{}, _actuator{}, _command_filtered{}, _accel_filtered{};
	float _cutoff{8.f};
	float _tau{0.02f};
	float _limit{0.5f};
	bool _valid{false};
};
