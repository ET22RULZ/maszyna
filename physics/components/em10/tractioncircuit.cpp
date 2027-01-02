/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/em10/tractioncircuit.h"
#include "physics/components/wheelsetadhesion.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>
#include <numeric>

namespace physics::em10
{
namespace
{
// LKa493.txt, reconstructed 1500 V curves. Fit 1500 I - M omega = R I^2 + P0
// independently at each field. These are effective losses, not winding measurements.
constexpr double referenceVoltage{1500.0};
constexpr double fixedLoss{8147.0}; // [W] at the speed of the reference curve
constexpr double fullResistance{0.6319};
constexpr double mediumResistance{0.5175};
constexpr double weakResistance{0.5597};
constexpr double maximumCurrent{310.0};

// 405E DTR I-III N, 2.3. Treat the full-field curve as including the permanent shunt.
double fieldShare(double const duty)
{
	// The DTR gives a further point at the change to 100 Hz.
	if (duty <= 0.84)
		return std::lerp(0.97, 0.75, std::clamp((duty - 0.8) / 0.04, 0.0, 1.0));
	if (duty <= 0.90)
		return std::lerp(0.75, 0.69, (duty - 0.84) / 0.06);
	return std::lerp(0.69, 0.50, (duty - 0.90) / 0.10);
}

struct FieldCurve
{
	double full;
	double medium;
	double weak;

	double at(double const duty) const
	{
		auto const share{fieldShare(duty)};
		if (share >= 0.75)
			return std::lerp(medium, full, (share - 0.75) / (0.97 - 0.75));
		return std::lerp(weak, medium, (share - 0.50) / 0.25);
	}
};

constexpr FieldCurve resistance{fullResistance, mediumResistance, weakResistance};

// Flux linkage [V s/rad] at the tabulated armature currents. Interpolate flux, not rpm,
// so starting from zero current does not require extrapolating to an infinite speed.
struct Sample
{
	double current;
	FieldCurve flux;
};

constexpr double linkage(double const current, double const rpm, double const ohms)
{
	return (referenceVoltage - current * ohms) / (rpm * std::numbers::pi / 30.0);
}

constexpr Sample sample(double const current, double const full, double const medium, double const weak)
{
	return {current, {linkage(current, full, fullResistance), linkage(current, medium, mediumResistance), linkage(current, weak, weakResistance)}};
}

constexpr auto firstShared{sample(99, 844.3, 1215.1, 1575.5)};

// Below 99 A only the full-field curve is available.
constexpr Sample lowCurrent(double const current, double const rpm)
{
	auto const fraction{current / firstShared.current};
	return {current, {linkage(current, rpm, fullResistance), firstShared.flux.medium * fraction, firstShared.flux.weak * fraction}};
}

constexpr std::array samples{
    Sample{}, lowCurrent(61, 1268.4), lowCurrent(80, 1029.8), firstShared, sample(105, 801.4, 1123.0, 1417.6),
    sample(110, 771.1, 1072.6, 1343.8), sample(120, 721.8, 998.3, 1242.9), sample(130, 686.6, 943.1, 1165.4),
    sample(140, 659.5, 897.2, 1098.0), sample(160, 619.3, 831.6, 1004.0), sample(180, 589.7, 779.3, 926.1),
    sample(193, 569.1, 737.6, 861.4), sample(200, 558.0, 723.5, 844.4), sample(220, 530.6, 685.9, 796.9), sample(240, 512.6, 657.9, 762.3),
    sample(260, 497.9, 631.1, 730.3), sample(280, 485.5, 602.9, 700.5), sample(300, 472.9, 576.9, 669.7),
    sample(310, 467.7, 563.4, 655.3)};

FieldCurve fluxAt(double const current)
{
	auto const upper{std::ranges::lower_bound(samples, current, {}, &Sample::current)};
	if (upper == samples.begin())
		return {};
	if (upper == samples.end())
		return samples.back().flux;
	auto const &lower{*std::prev(upper)};
	auto const fraction{(current - lower.current) / (upper->current - lower.current)};
	return {std::lerp(lower.flux.full, upper->flux.full, fraction), std::lerp(lower.flux.medium, upper->flux.medium, fraction), std::lerp(lower.flux.weak, upper->flux.weak, fraction)};
}

// A monotone voltage balance, bracketed by the caller. Fixed work also at the field transitions.
template <class Below>
double solve(double high, Below below)
{
	double low{0.0};
	for (int iteration = 0; iteration < 32; ++iteration)
	{
		auto const mid{std::midpoint(low, high)};
		if (below(mid))
			low = mid;
		else
			high = mid;
	}
	return std::midpoint(low, high);
}

struct Balance
{
	double supply;
	double omegaSum;
	double previous;
	double rate; // L/dt, backward Euler

	double required(double const current, double const duty, FieldCurve const &flux) const
	{
		return omegaSum * flux.at(duty) + 2.0 * resistance.at(duty) * current + rate * (current - previous);
	}

	// Solve for duty at the ordered current. At either rail solve for the actual current instead.
	void regulate(TractionCircuit::Group &group) const
	{
		auto const target{group.reference};
		auto const flux{fluxAt(target)};
		if (target <= 0.0 || required(target, 0.0, flux) <= 0.0)
		{
			group.duty = 0.0;
			group.current = rate > 0.0 && previous > 1e-8 ? currentAt(0.0, previous) : 0.0;
		}
		else if (required(target, 1.0, flux) >= supply)
		{
			group.duty = 1.0;
			group.current = currentAt(1.0, target);
		}
		else
		{
			group.duty = solve(1.0, [this, target, &flux](double duty) { return duty * supply < required(target, duty, flux); });
			group.current = target;
		}
	}

	double currentAt(double const duty, double const upper) const
	{
		return solve(upper, [this, duty](double current) { return required(current, duty, fluxAt(current)) < duty * supply; });
	}
};

void updateMoments(TractionCircuit::Group &group, std::array<double, 2> const &speeds)
{
	group.fieldShare = fieldShare(group.duty);
	auto const flux{fluxAt(group.current).at(group.duty)};
	auto const inverseRatedSpeed{flux / (referenceVoltage - group.current * resistance.at(group.duty))};
	// Fade the fitted rotational loss torque towards standstill. No negative traction at very low current.
	std::ranges::transform(speeds, group.moment.begin(), [flux, inverseRatedSpeed, &group](double omega) {
		auto const loss{fixedLoss * inverseRatedSpeed * std::min(1.0, omega * inverseRatedSpeed)};
		return std::max(0.0, group.current * flux - loss);
	});
}
} // namespace

TractionCircuit::Pulse TractionCircuit::Group::Switching() const
{
	// Nominal pulse settings for indication only. Keep the mean duty continuous across
	// the gaps in the documented modulation ranges (DTR I-III N, 2.3).
	using enum Mode;
	if (duty <= 0.0)
		return {};
	if (duty < 0.12)
		return {frequency, std::max(100.0 / 3.0, duty / 0.0004), 0.0004};
	if (duty < 0.90)
		return {pulseWidth, 300.0, std::min(0.0028, duty / 300.0)};
	if (duty < 1.0 - 1e-9)
		return {highDuty, 100.0, std::min(0.0098, duty / 100.0)};
	return {continuous, 0.0, 0.0};
}

bool TractionCircuit::Restore(Groups const &saved)
{
	auto const limit{std::clamp(config.maxCurrent, 0.0, maximumCurrent)};
	for (auto const &group : saved)
	{
		if (!(group.reference >= 0.0 && group.reference <= limit && group.current >= 0.0 && group.current <= limit &&
		      group.duty >= 0.0 && group.duty <= 1.0))
		{
			return false;
		}
		auto const maximum{group.current * fluxAt(group.current).at(group.duty) + 1e-6};
		if (!std::ranges::all_of(group.moment, [maximum](double moment) { return moment >= 0.0 && moment <= maximum; }))
		{
			return false;
		}
	}
	groups = saved;
	for (auto &group : groups)
	{
		group.fieldShare = fieldShare(group.duty);
	}
	return true;
}

double TractionCircuit::FaultCurrent(Inputs const &in, std::size_t const pair, double const ceiling) const
{
	// Estimate one missed turn-off at full conduction for the protection
	// contacts only. Use the longest published pulse independently of dt.
	constexpr double pulse{0.0098};
	auto const speed{std::abs(in.omega[2 * pair]) + std::abs(in.omega[2 * pair + 1])};
	Balance const fault{in.voltage, speed, groups[pair].current, config.inductance / pulse};
	if (fault.required(ceiling, 1.0, fluxAt(ceiling)) <= in.voltage)
	{
		return ceiling;
	}
	return fault.currentAt(1.0, ceiling);
}

void TractionCircuit::Update(Inputs const &in)
{
	if (!(in.dt > 0.0))
		return;

	auto const limit{std::clamp(config.maxCurrent, 0.0, maximumCurrent)};
	auto const rise{config.riseTime > 0.0 ? limit * in.dt / config.riseTime : limit};
	auto const order{std::clamp(in.demand, 0.0, limit)};
	auto const rate{std::max(0.0, config.inductance) / in.dt};
	for (std::size_t i = 0; i < groups.size(); ++i)
	{
		auto &group{groups[i]};
		auto const active{in.enabled[i] && in.voltage > 0.0};
		// WSLA feeds CBL. The thresholds and run-down rate are provisional.
		// Hysteresis keeps the regulator from switching on every small change of creep.
		auto const threshold{WheelsetAdhesion::slipVelocity * (group.slipping ? 0.5 : 1.0)};
		group.slipping = active && order > 0.0 && in.spin[i] > threshold;
		if (group.slipping)
		{
			// Start at the current actually reached, even if the PT is voltage-limited.
			constexpr double rundown{0.5}; // seconds from rated maximum to zero
			auto const previous{std::min(group.reference, group.current)};
			group.reference = std::clamp(previous - limit * in.dt / rundown, 0.0, order);
		}
		else
		{
			group.reference = active ? std::min(order, group.reference + rise) : 0.0;
		}
		std::array const speeds{std::abs(in.omega[2 * i]), std::abs(in.omega[2 * i + 1])};
		Balance const balance{active ? in.voltage : 0.0, speeds[0] + speeds[1], group.current, rate};
		balance.regulate(group);
		updateMoments(group, speeds);
	}
}

} // namespace physics::em10
