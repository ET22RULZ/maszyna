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
constexpr double atmosphere{100000}; // Pa, one bar in the reservoir model

bool validPump(LowVoltageCircuit::CompressorConfig const &c)
{
	auto const positive = {c.resistance, c.motorConstant, c.inertia, c.friction, c.displacement,
	                       c.efficiency, c.reservoir, c.fuseAmps, c.cutOut};
	return std::ranges::all_of(positive, [](double value) { return std::isfinite(value) && value > 0; })
	    && c.efficiency <= 1 && c.cutIn >= 0 && c.cutIn < c.cutOut && !c.contactor.startingContactor
	    && std::isfinite(c.resistance + c.contactor.contactResistance)
	    && std::isfinite(1 / c.resistance) && c.inertia * c.resistance / c.motorConstant / c.motorConstant > 1e-9;
}
} // namespace

bool LowVoltageCircuit::AddAuxiliaryCompressor(CompressorConfig const &config)
{
	if (pump || !validPump(config))
		return false;
	auto const coil{AddContactor(Bus::control, config.contactor)};
	if (!coil)
		return false;
	branches[*coil].managed = true;
	auto const motor{branches.size()};
	Branch armature{Kind::motor, Bus::control, Bus::control, 0, config.resistance + config.contactor.contactResistance,
	                config.fuseAmps, false};
	armature.managed = true;
	branches.push_back(armature);
	pump.emplace(config, CompressorState{motor, *coil});
	return true;
}

bool LowVoltageCircuit::SetCompressorSupply(bool const requested, double const pressure, double const maxPressure,
                                            bool const isolated)
{
	if (!pump || !std::isfinite(pressure) || pressure < 0 || !std::isfinite(maxPressure) || maxPressure <= 0)
		return false;
	pump->requested = requested;
	pump->state.pressure = std::min(pressure, maxPressure);
	pump->maxPressure = maxPressure;
	pump->isolated = isolated;
	return true;
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddPantographValve(PantographValve const valve,
                                                                                Contactor::Config const &config)
{
	auto const index{static_cast<std::size_t>(valve)};
	if (index >= valves.size() || valves[index] || config.startingContactor)
		return std::nullopt;
	auto const id{AddContactor(Bus::control, config)};
	if (id)
	{
		branches[*id].managed = true;
		valves[index] = id;
	}
	return id;
}

bool LowVoltageCircuit::ValveCommand(PantographValve const valve, bool const fallback) const
{
	auto const id{valves.at(static_cast<std::size_t>(valve))};
	return id ? Commanded(*id) : fallback;
}

bool LowVoltageCircuit::OperateValve(PantographValve const valve, bool const command, bool const fitted)
{
	auto const id{valves.at(static_cast<std::size_t>(valve))};
	if (!id)
		return command;
	branches[*id].enabled = command && fitted;
	return ContactorAt(*id).Closed();
}

void LowVoltageCircuit::prepareCompressor()
{
	if (!pump)
		return;
	auto &state{pump->state};
	auto const &config{pump->config};
	if (pump->maxPressure > 0 && state.pressure >= std::min(config.cutOut, pump->maxPressure))
		state.cutOut = true;
	else if (state.pressure <= config.cutIn)
		state.cutOut = false;
	auto &motor{branches[state.motor]};
	branches[state.contactor].enabled = pump->requested && !state.cutOut && !motor.blown;
	motor.enabled = ContactorAt(state.contactor).Closed();
	motor.emf = config.motorConstant * state.speed;
}

double LowVoltageCircuit::compressorStep() const
{
	// Bound the explicit speed update to a quarter of the armature's mechanical time constant.
	auto const &c{pump->config};
	return 0.25 * c.inertia * c.resistance / c.motorConstant / c.motorConstant;
}

bool LowVoltageCircuit::advanceCompressor(double const duration)
{
	if (!pump)
		return true;
	auto &state{pump->state};
	auto const &c{pump->config};
	// Free air compressed isothermally from one atmosphere to absolute tank pressure.
	// The check valve prevents the tank from driving the stopped piston backwards.
	auto const before{state.pressure};
	auto const torque{c.friction + atmosphere * c.displacement * std::log1p(state.pressure) / c.efficiency};
	auto const acceleration{(c.motorConstant * branches[state.motor].UsefulCurrent() - torque) / c.inertia};
	auto const next{std::max(0.0, state.speed + duration * acceleration)};
	auto turning{duration};
	if (next == 0)
		turning = acceleration < 0 ? std::min(duration, state.speed / -acceleration) : 0;
	auto const swept{0.5 * (state.speed + next) * turning * c.displacement};
	state.speed = next;
	state.flow = pump->isolated ? swept / duration : 0;
	if (pump->isolated)
	{
		// Keep the existing leakage law during standstill, including a stalled motor.
		auto const leakage{0.003 * std::max(1.0, state.pressure * 0.5) * (duration - turning)};
		state.pressure = std::clamp(state.pressure + swept / c.reservoir - leakage, 0.0, pump->maxPressure);
	}
	// The tank can fill and start leaking within one long vehicle step.
	if (Reading(Bus::control).voltage > 0 || Reading(Bus::converter).voltage > 0)
		balance.poweredPressurePeak = std::max({balance.poweredPressurePeak, before, state.pressure});
	return std::isfinite(next) && std::isfinite(state.flow) && std::isfinite(state.pressure);
}
} // namespace physics
