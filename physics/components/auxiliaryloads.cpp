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
namespace
{
bool positive(double const value)
{
	return std::isfinite(value) && value > 0;
}
} // namespace

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddBulb(Bus const bus, BulbConfig const &c,
                                                                     double const fuseAmps)
{
	if (!positive(c.volts) || !positive(c.watts) || !positive(c.coldFraction) || c.coldFraction > 1
	    || !positive(c.thermalTime) || !positive(c.exponent))
		return std::nullopt;
	auto const hot{c.volts * c.volts / c.watts};
	auto const id{AddLoad(bus, hot * c.coldFraction, fuseAmps)};
	if (id)
		bulbs.emplace_back(*id, c);
	return id;
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddMotor(Bus const bus, MotorConfig const &c,
                                                                      double const fuseAmps)
{
	if (!positive(c.volts) || !positive(c.resistance) || !positive(c.constant) || !positive(c.inertia)
	    || !positive(c.torque) || !positive((c.volts - c.resistance * c.torque / c.constant) / c.constant)
	    || !positive(c.inertia * c.resistance / c.constant / c.constant))
		return std::nullopt;
	auto const id{add({Kind::motor, bus, bus, 0, c.resistance, fuseAmps})};
	if (id)
		drives.emplace_back(*id, c);
	return id;
}

LowVoltageCircuit::LoadType LowVoltageCircuit::TypeOfLoad(BranchId const id) const
{
	if (id >= branches.size() || branches[id].managed)
		return LoadType::none;
	switch (branches[id].kind)
	{
	case Kind::load:
		return std::ranges::find(bulbs, id, &Filament::branch) == bulbs.end() ? LoadType::resistor : LoadType::bulb;
	case Kind::motor:
		return LoadType::motor;
	case Kind::powerLoad:
		return LoadType::regulated;
	case Kind::currentLoad:
		return LoadType::current;
	default:
		return LoadType::none;
	}
}

double LowVoltageCircuit::Output(BranchId const id) const
{
	auto const &branch{branches.at(id)};
	if (auto const bulb = std::ranges::find(bulbs, id, &Filament::branch); bulb != bulbs.end())
		return std::pow(bulb->heat, 2 * bulb->config.exponent);
	if (auto const motor = std::ranges::find(drives, id, &Drive::branch); motor != drives.end())
	{
		auto const &c{motor->config};
		auto const ratedSpeed{(c.volts - c.resistance * c.torque / c.constant) / c.constant};
		return motor->speed / ratedSpeed;
	}
	if (branch.faults.shortOhms > 0)
		return 0;
	if (branch.kind == Kind::powerLoad)
		return std::clamp(Reading(branch.from).voltage * branch.current / branch.demand, 0.0, 1.0);
	return branch.current > 0 ? 1.0 : 0.0;
}

double LowVoltageCircuit::loadStep(double limit) const
{
	for (auto const &bulb : bulbs)
		limit = std::min(limit, 0.1 * bulb.config.thermalTime);
	for (auto const &drive : drives)
	{
		auto const &c{drive.config};
		limit = std::min(limit, 0.25 * c.inertia * c.resistance / c.constant / c.constant);
	}
	return limit;
}

bool LowVoltageCircuit::advanceLoads(double const seconds)
{
	for (auto &bulb : bulbs)
	{
		auto &branch{branches[bulb.branch]};
		auto const &c{bulb.config};
		auto const volts{branch.UsefulCurrent() > 0 ? Reading(branch.from).voltage : 0.0};
		// First-order approximation of normalized filament temperature. The
		// equilibrium optical law is (U/Un)^exponent, including at a sag.
		auto const target{std::sqrt(volts / c.volts)};
		bulb.heat = std::lerp(bulb.heat, target, -std::expm1(-seconds / c.thermalTime));
		branch.resistance = c.volts * c.volts / c.watts * (c.coldFraction + (1 - c.coldFraction) * bulb.heat);
		if (!positive(branch.resistance))
			return false;
	}
	for (auto &drive : drives)
	{
		auto &branch{branches[drive.branch]};
		auto const &c{drive.config};
		auto const acceleration{(c.constant * branch.UsefulCurrent() - c.torque) / c.inertia};
		drive.speed = std::max(0.0, drive.speed + acceleration * seconds);
		branch.emf = c.constant * drive.speed;
		if (!std::isfinite(branch.emf))
			return false;
	}
	return true;
}
} // namespace physics
