/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/lowvoltagecircuit.h"
#include "physics/components/batterythevenin.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace physics
{
namespace
{
bool positive(double const value)
{
	return std::isfinite(value) && value > 0;
}
}

bool LowVoltageCircuit::AddCharger(BranchId const converter, ChargerConfig const &config)
{
	using enum Isolation;
	if (charger || !positive(config.feederOhms) || !positive(config.cableOhms) || !positive(config.fuseAmps)
	    || !std::isfinite(config.chargeAmps) || config.chargeAmps < 0)
		return false;

	// Build all three parts together. A rejected winding or source must leave no parallel path.
	auto trial{*this};
	trial.charger.emplace(ChargingState{}, config.pickupVolts, config.reverseAmps, config.tripDelay);
	auto &state{trial.charger->state};
	std::optional<BranchId> feeder;
	switch (config.isolation)
	{
	case reverseCurrentRelay:
		if (!positive(config.pickupVolts) || !positive(config.reverseAmps) || !std::isfinite(config.tripDelay)
		    || config.tripDelay < 0 || config.bac.startingContactor)
			return false;
		state.bac = trial.AddContactor(Bus::converter, config.bac);
		if (!state.bac)
			return false;
		feeder = trial.AddContact(*state.bac, Bus::converter, Bus::control, config.feederOhms);
		break;
	case diode:
	case electronic:
		if ((config.isolation == diode && !positive(config.diodeDrop))
		    || (config.isolation == electronic && config.chargeAmps == 0))
			return false;
		feeder = trial.Connect(Bus::converter, Bus::control, config.feederOhms);
		if (feeder)
		{
			auto &link{trial.branches[*feeder]};
			link.oneWay = true;
			link.emf = config.isolation == diode ? config.diodeDrop : 0;
		}
		break;
	default:
		return false;
	}

	auto const cable{trial.Connect(Bus::control, Bus::battery, config.cableOhms, config.fuseAmps)};
	if (!feeder || !cable || !trial.SelectConverter(converter))
		return false;
	state.feeder = *feeder;
	state.cable = *cable;
	trial.branches[*cable].currentLimit = config.chargeAmps;
	*this = std::move(trial);
	return true;
}

bool LowVoltageCircuit::SelectConverter(BranchId const id)
{
	if (!charger || id >= branches.size())
		return false;
	auto const &state{charger->state};
	// Never connect a stationary replacement machine through a closed BAC.
	if (state.bac && state.converter != id && ContactorAt(*state.bac).Closed())
		return false;
	auto const &selected{branches[id]};
	if (selected.kind != Kind::source || selected.from != Bus::converter
	    || (state.bac && selected.currentLimit > 0 && !selected.allowReverse))
		return false;
	for (auto &branch : branches)
		if (branch.kind == Kind::source && branch.from == Bus::converter)
			branch.enabled = false;
	branches[id].enabled = true;
	charger->state.converter = id;
	return true;
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddExternalCharger(double const volts, double const ohms,
                                                                            double const amps)
{
	if (!positive(volts) || !positive(amps))
		return std::nullopt;
	Branch supply{Kind::source, Bus::control, Bus::control, volts, ohms, 0, false};
	supply.currentLimit = amps;
	return add(supply);
}

bool LowVoltageCircuit::SetReverseRelayFailed(bool const failed)
{
	if (!charger || !charger->state.bac)
		return false;
	if (charger->state.failed != failed)
		charger->state.reverseSeconds = 0;
	charger->state.failed = failed;
	return true;
}

bool LowVoltageCircuit::reverseOverload() const
{
	auto const &state{charger->state};
	return !state.failed && !state.tripped && ContactorAt(*state.bac).Closed()
	    && thevenin::AboveLimit(-Current(state.converter), charger->reverseAmps);
}

bool LowVoltageCircuit::prepareRelay(double &duration)
{
	if (!charger || !charger->state.bac)
		return false;
	auto &state{charger->state};
	auto &coil{branches[*state.bac]};
	auto const &source{branches[state.converter]};
	auto const available{source.enabled && !source.blown};
	auto const closed{ContactorAt(*state.bac).Closed()};
	if (!closed && !coil.enabled)
	{
		// Only the isolated generator can reset the cut-out. Backfeed can hold
		// the bus above pickup until the armature has physically released.
		if (!available || !thevenin::AboveLimit(Reading(Bus::converter).voltage, charger->pickupVolts))
			state.tripped = false;
		else if (!state.tripped)
		{
			coil.enabled = true;
			return true;
		}
	}
	if (reverseOverload())
	{
		auto const left{charger->tripDelay - state.reverseSeconds};
		if (left > 0)
			duration = std::min(duration, left);
		else
			state.tripped = true;
	}
	if (coil.enabled && (!available || state.tripped))
	{
		coil.enabled = false;
		return true;
	}
	return false;
}

void LowVoltageCircuit::advanceRelay(double const duration)
{
	if (!charger || !charger->state.bac)
		return;
	auto &state{charger->state};
	if (!reverseOverload())
	{
		state.reverseSeconds = 0;
		return;
	}
	state.reverseSeconds += duration;
	if (state.reverseSeconds + 1e-12 >= charger->tripDelay)
	{
		state.tripped = true;
		branches[*state.bac].enabled = false;
	}
}
} // namespace physics
