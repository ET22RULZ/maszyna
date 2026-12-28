/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/contactor.h"

#include <algorithm>
#include <cmath>

namespace physics
{
bool Contactor::Initialize(Config const &definition)
{
	auto const &c{definition};
	auto const values = {c.nominalVoltage, c.resistance, c.inductance, c.pickupCurrent, c.dropoutCurrent,
	                     c.closingDelay, c.openingDelay, c.economizerResistance, c.contactResistance};
	if (!std::ranges::all_of(values, [](double value) { return std::isfinite(value) && value >= 0; })
	    || c.nominalVoltage == 0 || c.resistance == 0 || c.inductance == 0 || c.dropoutCurrent == 0
	    || c.closingDelay <= 1e-12 || c.openingDelay <= 1e-12
	    || c.pickupCurrent <= c.dropoutCurrent || !std::isfinite(c.resistance + c.economizerResistance)
	    || !std::isfinite((c.resistance + c.economizerResistance) / c.inductance))
		return false;
	config = c;
	state = {};
	return true;
}

double Contactor::Resistance() const
{
	return config.resistance + (state.closed ? config.economizerResistance : 0);
}

double Contactor::MeanCurrent(double const volts, double const seconds) const
{
	auto const ohms{Resistance()};
	auto const x{seconds * ohms / config.inductance};
	// Integral of the exponential winding current at a constant supply voltage.
	auto const weight{x < 1e-5 ? x * (0.5 - x / 6) : 1 + std::expm1(-x) / x};
	return std::lerp(state.current, volts / ohms, weight);
}

Contactor::Trial Contactor::Evaluate(bool const powered, double const volts, double const seconds, double const switchIn, bool const welded) const
{
	auto const ohms{Resistance()};
	auto const target{powered ? volts / ohms : 0.0};
	auto const tau{config.inductance / ohms};
	if (welded && state.closed)
	{
		auto const current{std::lerp(state.current, target, -std::expm1(-seconds / tau))};
		return {{current, 0, true}, seconds, powered ? MeanCurrent(volts, seconds) : 0.0, false};
	}
	auto const threshold{state.closed ? config.dropoutCurrent : config.pickupCurrent};
	auto const delay{state.closed ? config.openingDelay : config.closingDelay};
	auto const qualifies = [this, powered, threshold](double amps) {
		return state.closed ? amps <= threshold : powered && amps >= threshold;
	};
	// The controller already budgets both the electrical transient and armature travel.
	// At its deadline require real current feedback. A missed threshold leaves the
	// armature in place and the normal winding dynamics take over on the next step.
	if (switchIn > 0)
	{
		auto const due{switchIn <= seconds + 1e-12};
		auto const dt{switchIn < seconds - 1e-12 ? switchIn : seconds};
		auto const current{std::lerp(state.current, target, -std::expm1(-dt / tau))};
		auto const change{due && qualifies(current)};
		return {{current, 0, change != state.closed}, dt, powered ? MeanCurrent(volts, dt) : 0.0, change};
	}
	auto const initial{qualifies(state.current)};
	auto const final{qualifies(target)};
	// The current is monotone until a pole changes. Find the interval in which the
	// armature can move, including a possible reversal during its mechanical delay.
	double begin{};
	double end{seconds};
	if (initial != final)
	{
		auto const crossing{target == threshold ? seconds : tau * std::log((state.current - target) / (threshold - target))};
		if (initial)
			end = std::clamp(crossing, 0.0, seconds);
		else
			begin = crossing;
	}
	auto const remaining{delay - (initial ? state.elapsed : 0.0)};
	auto const change{(initial || final) && begin + remaining <= end + 1e-12 && (initial || target != threshold)};
	auto const dt{change ? std::clamp(begin + remaining, 0.0, seconds) : seconds};
	auto const current{std::lerp(state.current, target, -std::expm1(-dt / tau))};
	double elapsed{};
	if (!change && qualifies(current))
		elapsed = (initial ? state.elapsed : 0.0) + std::max(0.0, dt - begin);
	return {{current, elapsed, change != state.closed}, dt, powered ? MeanCurrent(volts, dt) : 0.0, change};
}

bool Contactor::Update(bool const powered, double const volts, double const seconds)
{
	if (config.resistance == 0 || !std::isfinite(volts) || volts < 0 || !std::isfinite(seconds) || seconds < 0)
		return false;
	auto remaining{seconds};
	while (remaining > 0)
	{
		auto const trial{Evaluate(powered, volts, remaining)};
		state = trial.next;
		remaining -= trial.duration;
	}
	return true;
}

bool Contactor::RestoreSnapshot(State const &saved)
{
	auto const delay{saved.closed ? config.openingDelay : config.closingDelay};
	if (config.resistance == 0 || !std::isfinite(saved.current) || saved.current < 0 || !std::isfinite(saved.elapsed)
	    || saved.elapsed < 0 || saved.elapsed >= delay)
		return false;
	state = saved;
	return true;
}
} // namespace physics
