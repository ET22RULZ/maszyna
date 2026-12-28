/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/lowvoltagecircuit.h"

#include <algorithm>
#include <cmath>

namespace physics
{
std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddRotaryConverter(RotaryConverter::Config const &config,
                                                                                double const fuseAmps)
{
	RotaryConverter model;
	if (!model.Initialize(config))
		return std::nullopt;
	auto const id{AddSource(Bus::converter, 0, config.generatorResistance, fuseAmps)};
	if (id)
	{
		branches[*id].currentLimit = config.currentLimit;
		branches[*id].allowReverse = config.allowReverse;
		branches[*id].driven = true;
		machines.emplace_back(model, *id);
	}
	return id;
}

RotaryConverter const *LowVoltageCircuit::RotaryAt(BranchId const id) const
{
	auto const machine{std::ranges::find(machines, id, &Machine::branch)};
	return machine == machines.end() ? nullptr : &machine->model;
}

bool LowVoltageCircuit::SetRotarySupply(double const volts)
{
	if (machines.empty() || !std::isfinite(volts) || volts < 0)
		return false;
	for (auto &machine : machines)
		machine.supply = volts;
	return true;
}

bool LowVoltageCircuit::SetRotarySupply(BranchId const id, double const volts)
{
	auto const machine{std::ranges::find(machines, id, &Machine::branch)};
	if (machine == machines.end() || !std::isfinite(volts) || volts < 0)
		return false;
	machine->supply = volts;
	return true;
}

bool LowVoltageCircuit::RestoreRotary(RotaryConverter::State const &saved)
{
	return !machines.empty() && machines.front().model.RestoreSnapshot(saved);
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddSupply(Bus const output, SupplyConfig const &config,
                                                                       double const fuseAmps)
{
	if (config.drive < DriveType::diesel || config.drive > DriveType::dcDc || config.volts <= 0
	    || !std::isfinite(config.amps) || config.amps <= 0 || !std::isfinite(config.efficiency)
	    || config.efficiency <= 0 || config.efficiency > 1 || !std::isfinite(config.volts * config.amps / config.efficiency)
	    || !std::isfinite(config.cutIn) || !std::isfinite(config.ratedInput) || config.cutIn < 0
	    || config.ratedInput <= config.cutIn
	    || (config.drive == DriveType::dcDc && (config.input >= Bus::count || config.input == output)))
		return std::nullopt;
	auto const id{AddSource(output, config.volts, config.ohms, fuseAmps)};
	if (id)
	{
		auto &branch{branches[*id]};
		branch.driven = true;
		branch.currentLimit = config.amps;
		supplies.emplace_back(config, *id);
	}
	return id;
}

bool LowVoltageCircuit::UsesLine() const
{
	return !machines.empty() || std::ranges::any_of(supplies, [](Supply const &s) {
		return s.config.drive == DriveType::staticConverter;
	});
}

bool LowVoltageCircuit::SetInputs(Inputs const values)
{
	if (!std::isfinite(values.dieselRpm) || !std::isfinite(values.axleRpm) || !std::isfinite(values.lineVolts)
	    || values.dieselRpm < 0 || values.lineVolts < 0)
		return false;
	inputs = values;
	return true;
}

void LowVoltageCircuit::prepareSources()
{
	for (auto &machine : machines)
	{
		auto &branch{branches[machine.branch]};
		auto const drive{branch.faults.open || branch.outage ? 0.0 : machine.supply};
		machine.port = machine.model.describe(drive, trialSeconds);
		branch.emf = machine.port.emf;
		branch.resistance = machine.port.resistance;
	}
	for (auto &supply : supplies)
	{
		auto const &config{supply.config};
		auto &branch{branches[supply.branch]};
		auto input{inputs.lineVolts};
		if (config.drive == DriveType::diesel)
			input = inputs.dieselRpm;
		if (config.drive == DriveType::axle)
			input = std::abs(inputs.axleRpm);
		if (config.drive == DriveType::dcDc)
			input = 0; // start with the unloaded primary, including after a change of topology
		branch.unpowered = input <= config.cutIn;
		branch.emf = supply.emf(input);
		supply.inputSiemens = 0;
		supply.low = 0;
		supply.high = 0;
	}
}

bool LowVoltageCircuit::isolateDrives()
{
	bool changed{};
	for (auto &machine : machines)
	{
		auto &branch{branches[machine.branch]};
		auto const drive{machine.port.motorVoltage};
		if (drive > 0 && machine.model.Definition().motorConstant * machine.port.SpeedAt(branch.current) > drive)
		{
			// A coasting motor cannot regenerate into the high-voltage line.
			machine.port = machine.model.describe(0, trialSeconds);
			branch.emf = machine.port.emf;
			branch.resistance = machine.port.resistance;
			changed = true;
		}
	}
	return changed;
}

double LowVoltageCircuit::Supply::emf(double const input) const
{
	return config.volts * std::clamp((input - config.cutIn) / (config.ratedInput - config.cutIn), 0.0, 1.0);
}

bool LowVoltageCircuit::setConversionVoltage()
{
	bool changed{};
	for (auto &supply : supplies)
	{
		auto const &config{supply.config};
		if (config.drive != DriveType::dcDc)
			continue;
		auto &branch{branches[supply.branch]};
		auto const input{Reading(config.input).voltage};
		auto const emf{supply.emf(input)};
		if (std::abs(emf - branch.emf) > 1e-10)
		{
			branch.unpowered = emf == 0;
			branch.emf = emf;
			changed = true;
		}
	}
	return changed;
}

bool LowVoltageCircuit::updateConversion()
{
	bool changed{};
	for (auto &supply : supplies)
	{
		auto const &config{supply.config};
		if (config.drive != DriveType::dcDc)
			continue;
		auto const &branch{branches[supply.branch]};
		auto const input{Reading(config.input).voltage};
		auto const watts{Reading(branch.from).voltage * branch.current / config.efficiency};
		auto const actual{supply.inputSiemens * input * input};
		if (std::abs(watts - actual) <= 1e-7)
			continue;
		// On a weak feeder a full-power trial can collapse the primary below cut-in.
		// Bracket the input conductance and stay on the high-voltage solution.
		auto const previous{supply.inputSiemens - supply.low};
		if (actual > watts)
			supply.high = supply.inputSiemens;
		else
			supply.low = supply.inputSiemens;
		if (supply.high > supply.low)
			supply.inputSiemens = std::lerp(supply.low, supply.high, 0.5);
		else
		{
			// A nearly saturated feeder can converge very slowly from below.
			// Extrapolate contracting increments, then verify both ports again.
			auto const delta{watts / input / input - supply.inputSiemens};
			auto const gain{previous > delta ? std::min(8.0, previous / (previous - delta)) : 1.0};
			supply.inputSiemens += gain * delta;
		}
		changed = true;
	}
	return changed;
}

void LowVoltageCircuit::accountSupplies(double const seconds)
{
	for (auto const &supply : supplies)
	{
		auto const &branch{branches[supply.branch]};
		auto const output{Reading(branch.from).voltage * branch.current * seconds};
		auto const input{output / supply.config.efficiency};
		balance.conversionLossJ += input - output;
		switch (supply.config.drive)
		{
		case DriveType::diesel: balance.dieselInputJ += input; break;
		case DriveType::axle: balance.axleInputJ += input; break;
		case DriveType::staticConverter: balance.lineInputJ += input; break;
		case DriveType::dcDc:
			// The output and primary draw are internal transfers. Only the loss leaves the grid.
			balance.sourceJ -= output;
			balance.loadJ += input - output;
			break;
		}
	}
}

bool LowVoltageCircuit::advanceRotary(double const duration)
{
	for (auto &machine : machines)
	{
		auto const &branch{branches[machine.branch]};
		auto const connected{branch.Available() && branch.region != Region::blocked};
		auto const volts{connected ? Reading(branch.from).voltage : machine.port.emf};
		if (!machine.model.advance(machine.port, volts, branch.current, duration, balance.rotary))
			return false;
	}
	return true;
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddStarter(Bus const bus, double const ohms, double const fuseAmps)
{
	if (starter)
		return std::nullopt;
	auto const id{AddLoad(bus, ohms, fuseAmps)};
	if (id)
	{
		starter.emplace(*id);
		branches[*id].managed = true;
		StopCranking();
	}
	return id;
}

void LowVoltageCircuit::StopCranking()
{
	if (starter)
		branches[starter->branch].enabled = false;
}

double LowVoltageCircuit::Crank(double const flux, double const saturationAmps, double const radiansPerSecond)
{
	if (!starter || !std::isfinite(flux * radiansPerSecond) || !std::isfinite(saturationAmps)
	    || flux <= 0 || saturationAmps <= 0 || radiansPerSecond < 0)
		return 0;
	starter->backEmf = flux * radiansPerSecond;
	starter->saturationAmps = saturationAmps;
	auto &branch{branches[starter->branch]};
	branch.enabled = true;
	return branch.Available() ? branch.UsefulCurrent() : 0;
}

double LowVoltageCircuit::Starter::current(double const volts, double const ohms) const
{
	// The same two-volt brush drop and series field as the selective diesel starter.
	if (volts <= 2)
		return 0;
	double low{};
	auto high{(volts - 2) / ohms};
	for (int i = 0; i < 50; ++i)
	{
		auto const amps{0.5 * (low + high)};
		if (ohms * amps + backEmf * std::tanh(amps / saturationAmps) < volts - 2)
			low = amps;
		else
			high = amps;
	}
	return 0.5 * (low + high);
}
} // namespace physics
