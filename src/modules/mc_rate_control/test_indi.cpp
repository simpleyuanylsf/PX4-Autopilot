#include "IndiRateControl.hpp"
#include <cassert>
#include <limits>
#include <iostream>

int main()
{
	using V = IndiRateControl::Vec;
	IndiRateControl c;
	V g{100.f, 120.f, 15.f}, k{8.f, 8.f, 4.f}, zero{}, out{};
	assert(c.configure(g, k, 8.f, .02f, .5f));
	c.reset(zero, zero);
	assert(c.update(zero, zero, zero, zero, .004f, out));
	assert(out == zero);
	// All axes: reject a constant unknown acceleration in a lagged plant.
	V rate{}, act{}, accel{}, disturbance{3.f, -2.f, 1.f};

	for (int n = 0; n < 5000; ++n) {
		assert(c.update(rate, zero, accel, zero, .004f, out));

		for (unsigned i = 0; i < 3; ++i) {
			assert(std::isfinite(out[i]) && std::abs(out[i]) <= .5f);
			act[i] += .004f / (.02f + .004f) * (out[i] - act[i]);
			accel[i] = g[i] * act[i] + disturbance[i];
			rate[i] += .004f * accel[i];
		}
	}

	for (unsigned i = 0; i < 3; ++i) {
		assert(std::abs(rate[i]) < .005f);
		assert(std::abs(out[i] + disturbance[i] / g[i]) < .002f);
	}

	V bad{}; bad[0] = std::numeric_limits<float>::quiet_NaN();
	assert(!c.update(bad, zero, zero, zero, .004f, out));
	assert(!c.update(zero, zero, zero, zero, .1f, out));
	assert(c.update(rate, zero, accel, zero, .004f, out));
	c.reset(zero, zero);
	V big{100.f, -100.f, 100.f};
	assert(c.update(zero, big, zero, zero, .004f, out));
	assert(out[0] == .5f && out[1] == -.5f && out[2] == .5f);
	g[0] = 0.f; assert(!c.configure(g, k, 8.f, .02f, .5f));
	assert(!c.update(zero, zero, zero, zero, .004f, out));
	std::cout << "PASS: equilibrium, lagged disturbance rejection, bounded output, invalid input/configuration\n";
}
