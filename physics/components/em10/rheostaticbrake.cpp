/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/em10/rheostaticbrake.h"

#include <algorithm>
#include <cmath>

namespace physics::em10
{
namespace
{
// Approximate wheel force [kN] read from 405E-I-II A, attachment 3, fig. 4.
// The columns below 50 km/h correspond to the four current-sum curves.
constexpr std::array speeds{0., 2., 5., 8., 10., 12., 15., 18., 21., 25., 27., 30., 33., 40., 45., 50.};
struct Curve
{
	double peak;
	double limit; // It + Iw [A]
	double plateau; // It [A]
	double knee; // km/h
	double initialField; // Iw just below 50 km/h [A]
	double finalField; // extrapolated Iw at rest [A]
	std::array<double, speeds.size()> force;
};
constexpr std::array curves{
    Curve{58, 200, 160, 33, 28, 175, {0, 29, 52, 58, 57, 55, 52, 50, 47, 44, 42, 39, 36, 30, 27, 24}},
    Curve{87, 250, 180, 27, 32, 200, {0, 33, 65, 83, 87, 87, 85, 82, 77, 69, 62, 54, 49, 39, 35, 32}},
    Curve{120, 300, 200, 23, 36, 225, {0, 35, 77, 106, 115, 120, 119, 116, 110, 89, 77, 66, 59, 49, 44, 40}},
    Curve{155, 350, 250, 21, 40, 250, {0, 37, 87, 122, 139, 150, 155, 153, 146, 122, 112, 101, 91, 76, 68, 61}}};

struct Point
{
	double armature;
	double field;
	double force;
};

Point parallelPoint(Curve const &curve, double const speed)
{
	auto const upper{std::ranges::upper_bound(speeds, speed)};
	auto const i{static_cast<std::size_t>(upper - speeds.begin())};
	auto const fraction{(speed - speeds[i - 1]) / (speeds[i] - speeds[i - 1])};
	auto const force{std::lerp(curve.force[i - 1], curve.force[i], fraction)};
	auto const kneeField{curve.limit - curve.plateau};
	if (speed >= curve.knee)
	{
		return {curve.plateau, std::lerp(kneeField, curve.initialField, (speed - curve.knee) / (50.0 - curve.knee)), force};
	}
	auto const field{std::lerp(curve.finalField, kneeField, speed / curve.knee)};
	return {curve.limit - field, field, force};
}

Point operatingPoint(double const speed, double const order)
{
	auto const scale{std::min(1.0, order / curves.front().peak)};
	if (speed >= 50.0)
	{
		// Common series circuit. Nearly constant braking power, no extra effort above Vmax.
		return {100.0 * scale, std::lerp(44.0, 28.0, std::min(1.0, (speed - 50.0) / 30.0)) * scale, 1200.0 / speed * scale};
	}
	auto const upper{std::ranges::lower_bound(curves, order, {}, &Curve::peak)};
	if (upper == curves.begin())
	{
		auto const p{parallelPoint(*upper, speed)};
		return {p.armature * scale, p.field * scale, p.force * scale};
	}
	auto const &lower{*(upper - 1)};
	auto const a{parallelPoint(lower, speed)};
	auto const b{parallelPoint(*upper, speed)};
	auto const t{(order - lower.peak) / (upper->peak - lower.peak)};
	return {std::lerp(a.armature, b.armature, t), std::lerp(a.field, b.field, t), std::lerp(a.force, b.force, t)};
}
} // namespace

double RheostaticBrake::LocalDemand(double const handle)
{
	// Provisional calibration. H2 lies between the two lowest published curves.
	if (!(handle > 0.0))
	{
		return 0.0;
	}
	constexpr std::array peaks{0., 0., 58., 72.5, 87., 120., 155.};
	auto const notch{std::lround(std::clamp(handle, 0.0, 1.0) * positions)};
	return peaks[notch] / peaks.back();
}

void RheostaticBrake::Update(double const speed, double const demand, std::array<bool, 2> const &enabled)
{
	auto const order{std::clamp(demand, 0.0, 1.0)};
	auto const groups{static_cast<int>(enabled[0]) + static_cast<int>(enabled[1])};
	if (order > 0.0 && speed >= cutoff && groups > 0)
	{
		sh = enabled;
		parallel = speed < 50.0;
		auto const point{operatingPoint(speed, order * curves.back().peak)};
		armature = point.armature;
		field = point.field;
		force = point.force * 500.0 * groups;
	}
	else
	{
		// PPUL releases SH only after PUL has seen zero current.
		if (armature == 0.0)
		{
			sh = {};
			parallel = false;
		}
		armature = field = force = 0.0;
	}
}

} // namespace physics::em10
