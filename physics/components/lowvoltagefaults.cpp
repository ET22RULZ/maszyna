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
#include <limits>

namespace physics
{
bool LowVoltageCircuit::SetFaults(BranchId const id, Faults const faults)
{
	if (id >= branches.size())
		return false;
	auto &branch{branches[id]};
	auto const converter{branch.kind == Kind::source && (branch.from == Bus::converter || branch.driven)};
	if (faults.open && !branch.pack && !converter && branch.kind != Kind::coil)
		return false;
	if (faults.welded && (!isCoil(id) || !ContactorAt(id).Closed()))
		return false;
	if (faults.extraOhms != 0 && (branch.kind != Kind::link || faults.extraOhms < 0
	                            || !std::isfinite(branch.resistance + faults.extraOhms)))
		return false;
	if (faults.shortOhms != 0)
	{
		if (branch.kind != Kind::load && branch.kind != Kind::currentLoad && branch.kind != Kind::powerLoad
		    && branch.kind != Kind::motor)
			return false;
		if (faults.shortOhms <= 0 || !std::isfinite(faults.shortOhms) || !std::isfinite(1 / faults.shortOhms))
			return false;
	}
	branch.faults = faults;
	return true;
}

bool LowVoltageCircuit::SetCellShorted(BranchId const id, bool const shorted)
{
	if (id >= branches.size() || !branches[id].pack)
		return false;
	return std::visit([shorted](auto &battery) {
		auto state{battery.TakeSnapshot()};
		state.cellShorted = shorted;
		return battery.RestoreSnapshot(state);
	}, packs[*branches[id].pack].model);
}

bool LowVoltageCircuit::CellShorted(BranchId const id) const
{
	return branches.at(id).pack && std::visit([](auto const &battery) { return battery.CellShorted(); }, BatteryAt(id));
}

void LowVoltageCircuit::SetConverterOutage(bool const failed)
{
	for (auto &branch : branches)
		if (branch.kind == Kind::source && branch.from == Bus::converter)
			branch.outage = failed;
	for (auto const &supply : supplies)
	{
		auto const drive{supply.config.drive};
		branches[supply.branch].outage = failed && (drive == DriveType::staticConverter || drive == DriveType::dcDc);
	}
}

bool LowVoltageCircuit::SetExcitationFault(RotaryConverter::ExcitationFault const fault)
{
	return !machines.empty() && SetExcitationFault(machines.front().branch, fault);
}

bool LowVoltageCircuit::SetExcitationFault(BranchId const id, RotaryConverter::ExcitationFault const fault)
{
	auto const machine{std::ranges::find(machines, id, &Machine::branch)};
	if (machine == machines.end() || fault < RotaryConverter::ExcitationFault::none || fault > RotaryConverter::ExcitationFault::fieldLoss)
		return false;
	machine->model.excitation = fault;
	return true;
}

bool LowVoltageCircuit::BlowFuse(BranchId const id)
{
	if (id >= branches.size() || branches[id].fuseAmps <= 0)
		return false;
	auto &branch{branches[id]};
	branch.blown = true;
	branch.heat = 1;
	return true;
}

bool LowVoltageCircuit::SetFuseI2t(BranchId const id, double const ampSquaredSeconds)
{
	if (id >= branches.size() || ampSquaredSeconds <= 0)
		return false;
	auto &branch{branches[id]};
	if (branch.fuseAmps <= 0 || branch.blown || branch.heat != 0)
		return false;
	auto const tau{ampSquaredSeconds / branch.fuseAmps / branch.fuseAmps};
	if (!std::isfinite(tau) || tau <= 0)
		return false;
	branch.fuseTime = tau;
	return true;
}

// dH/dt = (I/In)^2 / tau - H / tau. H=1 melts the element. At high
// currents cooling becomes negligible and the integral tends to In^2*tau.
double LowVoltageCircuit::Branch::TimeToMelt() const
{
	if (blown || fuseAmps <= 0 || !thevenin::AboveLimit(std::abs(current), fuseAmps))
		return std::numeric_limits<double>::infinity();
	if (fuseTime == 0)
		return 0;
	auto const ratio{std::abs(current) / fuseAmps};
	return fuseTime * std::log1p((1 - heat) / ((ratio - 1) * (ratio + 1)));
}

bool LowVoltageCircuit::checkFuses(double &duration)
{
	bool opened{};
	for (auto &branch : branches)
	{
		auto const time{branch.TimeToMelt()};
		// Re-solving a shorter interval changes the mean coil current. Once the
		// remaining melt time is sub-picosecond, another split can round back
		// to the same heat. A zero-time sample must still leave a cold fuse intact.
		if (time <= 0 || (duration > 0 && time <= 1e-12))
		{
			branch.blown = true;
			branch.heat = 1;
			opened = true;
		}
		else
			duration = std::min(duration, time);
	}
	return opened;
}

bool LowVoltageCircuit::advanceFuses(double const duration)
{
	bool opened{};
	for (auto &branch : branches)
	{
		if (branch.fuseTime == 0 || branch.blown)
			continue;
		if (branch.TimeToMelt() <= duration * (1 + 1e-12))
		{
			branch.blown = true;
			branch.heat = 1;
			opened = true;
			continue;
		}
		auto const ratio{branch.current / branch.fuseAmps};
		auto const weight{-std::expm1(-duration / branch.fuseTime)};
		branch.heat = std::min(std::nextafter(1.0, 0.0), std::lerp(branch.heat, ratio * ratio, weight));
	}
	return opened;
}
} // namespace physics
