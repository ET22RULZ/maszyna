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
#include <format>
#include <numbers>

namespace physics
{
namespace
{
// Parallel strings can differ in age, capacity and chemistry. Weight their
// SOC by present capacity, and SOH and temperature by nameplate capacity.
struct Bank
{
	double rated{};
	double present{};
	double stored{};
	double temperature{};
	double remaining{};

	void add(auto const &model, int const series)
	{
		auto const &condition{model.Condition()};
		auto const nominal{model.config.capacityAh};
		auto const capacity{nominal * condition.capacitySOH};
		rated += nominal;
		present += capacity;
		stored += capacity * model.StateOfCharge();
		temperature += nominal * condition.temperatureC;
		remaining += model.RemainingCapacityAh({StoragePort::Mode::discharge, series});
	}
};
} // namespace

LowVoltageMeters LowVoltageCircuit::ReadMeters(bool const batteryOn) const
{
	LowVoltageMeters result;
	result.valid = !Empty();
	result.batteryVoltage = Reading(Bus::battery).voltage;
	result.controlVoltage = Reading(Bus::control).voltage;
	result.converterVoltage = Reading(Bus::converter).voltage;
	result.converterCurrent = Reading(Bus::converter).sourceCurrent;
	for (auto const &bus : readings)
		result.loadCurrent += bus.loadCurrent;

	Bank bank;
	bool packConnected{};
	bool batteryFuse{};
	for (auto const &pack : packs)
	{
		auto const &source{branches[pack.branch]};
		if (source.from == Bus::battery)
		{
			std::visit([&bank, &pack](auto const &model) { bank.add(model, pack.series); }, pack.model);
			result.batteryCurrent += source.current;
			packConnected |= source.Available();
		}
		batteryFuse |= source.blown;
		result.fault |= CellShorted(pack.branch);
		if (source.region == Region::blocked)
			result.protection = 1;
	}
	if (bank.present > 0)
	{
		result.soc = 100 * bank.stored / bank.present;
		result.soh = 100 * bank.present / bank.rated;
		result.temperatureC = bank.temperature / bank.rated;
		result.capacityAh = bank.remaining;
	}
	result.charging = result.batteryCurrent < -1e-8;
	result.connected = packConnected && std::ranges::any_of(branches, [batteryOn](Branch const &branch) {
		return branch.kind == Kind::link && (branch.from == Bus::battery || branch.to == Bus::battery)
		    && branch.Conducts(batteryOn) && branch.region != Region::blocked;
	});
	if (charger)
	{
		auto const &state{charger->state};
		result.converterCurrent = Current(state.converter);
		result.relayTripped = state.tripped;
		result.relayFailed = state.failed;
		result.contactorClosed = state.bac && ContactorAt(*state.bac).Closed();
		batteryFuse |= FuseBlown(state.cable);
	}
	if (batteryFuse)
		result.protection = 2;
	result.fuseBlown = std::ranges::any_of(branches, &Branch::blown);
	result.fault |= result.fuseBlown || result.relayTripped || result.relayFailed || result.protection != 0;
	result.fault |= std::ranges::any_of(branches, [](Branch const &branch) {
		return branch.faults.Active() || branch.outage;
	});

	for (auto const &drive : machines)
	{
		auto const &machine{drive.model};
		auto const &config{machine.Definition()};
		result.fault |= machine.Excitation() != RotaryConverter::ExcitationFault::none;
		auto const &port{drive.port};
		auto const speed{port.SpeedAt(Current(drive.branch))};
		result.inputCurrent += std::max(0.0, (port.motorVoltage - config.motorConstant * speed) / config.motorResistance);
		if (&drive != &machines.front())
			continue;
		result.rpm = machine.Speed() * 30 / std::numbers::pi;
		result.fieldPercent = 100 * machine.Field();
		result.fieldCalibrated = config.fullFieldAmps > 0;
		result.fieldCurrent = config.fullFieldAmps * machine.Field();
	}
	return result;
}

std::string LowVoltageMeters::CsvLine(double const seconds) const
{
	auto const field{fieldCalibrated ? std::format("{}", fieldCurrent) : std::string{}};
	return std::format("{},{},{},{},{},{},{},{},{},{},{},{},{},{:d},{:d},{},{:d},{:d},{},{:d},{:d},{:d},{:d},{}\n",
	                   seconds, batteryVoltage, batteryCurrent, soc, soh, temperatureC, controlVoltage, rpm,
	                   converterVoltage, converterCurrent, field, inputCurrent, loadCurrent, relayTripped, contactorClosed,
	                   capacityAh, charging, connected, protection, relayFailed, fuseBlown, fault, valid, fieldPercent);
}
} // namespace physics
