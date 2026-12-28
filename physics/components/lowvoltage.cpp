/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/lowvoltage.h"

#include <algorithm>
#include <bit>

namespace physics
{
namespace
{
bool matchesLoad(LowVoltageSupply::Device const device, LowVoltageCircuit::LoadType const type, int const channel)
{
	using enum LowVoltageSupply::Device;
	using Type = LowVoltageCircuit::LoadType;
	if (type == Type::none)
		return false;
	if (device != frontLight && device != rearLight && device != cab && channel != 0)
		return false;
	switch (device)
	{
	case frontLight:
	case rearLight:
	{
		constexpr int lamps{light::headlight_left | light::headlight_upper | light::headlight_right | light::redmarker_left
		                    | light::redmarker_right | light::auxiliary_left | light::auxiliary_right
		                    | light::highbeamlight_left | light::highbeamlight_right};
		return channel > 0 && (channel & lamps) != 0 && std::has_single_bit(static_cast<unsigned>(channel))
		    && (type == Type::bulb || type == Type::regulated);
	}
	case cab:
	case instruments:
	case hasler:
	case compartment:
	case vigilanceLamp:
	case shpLamp:
		return channel >= 0 && channel < 3 && (type == Type::bulb || type == Type::regulated);
	case wipers:
		return type == Type::motor;
	case windowHeat:
		return type == Type::resistor;
	case etcs:
		return type == Type::regulated;
	case doors:
	case radioIdle:
	case radioReceive:
	case radioTransmit:
	case security:
	case securityAlarm:
		return type == Type::regulated || type == Type::current || type == Type::resistor;
	}
	return false;
}
} // namespace

bool LowVoltageSupply::Wire(Device const device, LowVoltageCircuit::BranchId const branch, int const channel)
{
	auto const duplicate = [device, branch, channel](Connection const &existing) {
		return existing.branch == branch || (existing.device == device && existing.channel == channel);
	};
	if (!matchesLoad(device, circuit.TypeOfLoad(branch), channel) || std::ranges::any_of(wiring, duplicate)
	    || !circuit.SetEnabled(branch, false))
		return false;
	wiring.emplace_back(device, branch, channel);
	return true;
}

double LowVoltageSupply::Level(Device const device, double const fallback, int const channel) const
{
	for (auto const &connection : wiring)
		if (connection.device == device && connection.channel == channel)
			return circuit.Output(connection.branch);
	return fallback;
}

void LowVoltageSupply::command(Device const device, bool const enabled, int const channel)
{
	for (auto const &connection : wiring)
		if (connection.device == device && connection.channel == channel)
			(void)circuit.SetEnabled(connection.branch, enabled);
}

void LowVoltageSupply::SwitchCabLight(int const cab, bool const enabled)
{
	command(Device::cab, enabled, cab);
}

void LowVoltageSupply::SwitchInstruments(bool const enabled)
{
	command(Device::instruments, enabled);
	command(Device::hasler, enabled); // Only the backlight draws power from the instrument circuit.
}

void LowVoltageSupply::SwitchWindowHeat(bool const enabled)
{
	command(Device::windowHeat, enabled);
}

bool LowVoltageSupply::UpdateCircuit(double const seconds, std::span<LowVoltageCircuit::SwitchEvent const> const events)
{
	return refresh(circuit.Update(batteryOn, seconds, events));
}

bool LowVoltageSupply::UpdateConsist(std::span<LowVoltageSupply *const> group, std::span<LowVoltageCircuit::Cable> cables,
                                     double const seconds)
{
	std::vector<LowVoltageCircuit::Unit> units;
	for (auto *supply : group)
	{
		if (!supply || !supply->HasCircuit())
			return false;
		units.emplace_back(&supply->circuit, supply->batteryOn);
	}
	auto const success{LowVoltageCircuit::UpdateConsist(units, cables, seconds)};
	for (auto *supply : group)
		supply->refresh(success);
	return success;
}

bool LowVoltageSupply::refresh(bool const success)
{
	circuitSettled = success;
	if (!HasCircuit())
		return circuitSettled;
	if (!circuitSettled)
	{
		meters.valid = false;
		meters.fault = true;
		return false;
	}
	meters = circuit.ReadMeters(batteryOn);
	meters.valid = true; // also a through-wired car with no local branches
	batteryVoltage = circuit.Reading(LowVoltageBus::battery).voltage;
	// These historical names refer to the control and converter circuits, irrespective of nominal voltage.
	SetSupply(circuit.Reading(LowVoltageBus::control).voltage, circuit.Reading(LowVoltageBus::converter).voltage > 0);
	return true;
}
} // namespace physics
