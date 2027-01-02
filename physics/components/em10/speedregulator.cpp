/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/em10/speedregulator.h"

#include "physics/components/em10/tractioncircuit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>

namespace physics::em10
{
namespace
{
// 405E contact programme for NV, positions 1 to 20 in km/h.
constexpr std::array speeds{0, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20, 30, 40, 50, 60, 70, 80};
constexpr double maximumCurrent{TractionCircuit::Config{}.maxCurrent}; // A per converter
} // namespace

bool SpeedRegulator::ValidTarget(double const target)
{
	return std::ranges::find(speeds, target) != speeds.end();
}

double SpeedRegulator::Step(double const target, int const direction)
{
	auto const current{std::ranges::find(speeds, target)};
	if (current == speeds.end())
	{
		return 0.0;
	}
	if (direction > 0 && std::next(current) != speeds.end())
	{
		return *std::next(current);
	}
	if (direction < 0 && current != speeds.begin())
	{
		return *std::prev(current);
	}
	return target;
}

bool SpeedRegulator::Restore(double const saved)
{
	if (!(saved >= -1.0 && saved <= 1.0))
	{
		return false;
	}
	integral = saved;
	return true;
}

SpeedRegulator::Order SpeedRegulator::Update(double const dt, double const target, double const speed, double const currentLimit, bool const slipping)
{
	if (!(currentLimit > 0.0 && target > 0.0 && ValidTarget(target)))
	{
		Reset();
		return {};
	}
	// The DTR specifies the signals, not the RUPZ gains. Integrate near
	// the target to carry running resistance without winding up on a long start.
	constexpr double proportionalGain{0.30}; // per km/h
	constexpr double integralGain{0.04}; // per (km/h s)
	auto const error{target - speed};
	auto const limit{std::min(1.0, currentLimit / maximumCurrent)};
	auto const proportional{proportionalGain * error};
	integral = std::clamp(integral, -limit, limit);
	if (std::abs(error) > 1.0 && error * integral < 0.0)
	{
		// A change of gradient can leave a large holding effort in the wrong direction.
		Reset();
	}
	if (!slipping && dt > 0.0 && std::abs(error) <= 1.0)
	{
		auto const request{proportional + integral};
		if ((error > 0.0 && request < limit) || (error < 0.0 && request > -limit))
		{
			integral = std::clamp(integral + integralGain * error * dt, -limit, limit);
		}
	}
	auto const effort{std::clamp(proportional + integral, -limit, limit)};
	return {std::min(currentLimit, maximumCurrent * std::max(0.0, effort)), std::max(0.0, -effort)};
}

} // namespace physics::em10
