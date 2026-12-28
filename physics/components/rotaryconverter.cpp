/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/rotaryconverter.h"

#include <algorithm>
#include <cmath>

namespace physics
{
bool RotaryConverter::Initialize(Config const &definition)
{
	auto const &c{definition};
	auto const positive = {c.inertia, c.drag, c.motorConstant, c.motorResistance, c.generatorConstant,
	                       c.generatorResistance, c.regulatedVoltage, c.currentLimit, c.fieldTime, c.fieldDecay};
	if (!std::isfinite(c.fullFieldAmps) || c.fullFieldAmps < 0)
		return false;
	if (!std::ranges::all_of(positive, [](double value) { return std::isfinite(value) && value > 0; }))
		return false;
	RotaryConverter trial;
	trial.config = c;
	if (trial.maxStep() < 1e-9 || !std::isfinite(trial.maxStep()))
		return false;
	*this = trial;
	return true;
}

bool RotaryConverter::RestoreSnapshot(State const &saved)
{
	if (config.inertia <= 0 || !std::isfinite(saved.speed) || saved.speed < 0 || !std::isfinite(saved.field)
	    || saved.field < 0 || saved.field > 1 || !std::isfinite(config.inertia * saved.speed * saved.speed))
		return false;
	state = saved;
	return true;
}

double RotaryConverter::maxStep() const
{
	// Bound the midpoint step even with a shorted output and full field.
	auto const damping{config.drag + config.motorConstant * config.motorConstant / config.motorResistance
	                   + config.generatorConstant * config.generatorConstant / config.generatorResistance};
	return std::min(config.inertia / damping, 0.1 * config.fieldTime);
}

RotaryConverter::Port RotaryConverter::describe(double const supply, double const seconds) const
{
	// J (w1-w0)/dt = km (U-km*w)/Rm - B*w - kg*field*Ig, w = (w0+w1)/2.
	// Eliminating w gives a Thevenin port, including the response to generator load.
	auto const motor{supply > 0 ? config.motorConstant / config.motorResistance : 0.0};
	auto const generator{config.generatorConstant * state.field};
	auto const halfStep{0.5 * seconds / config.inertia};
	auto const divisor{1 + halfStep * (config.drag + motor * config.motorConstant)};
	auto const freeSpeed{(state.speed + halfStep * motor * supply) / divisor};
	auto const speedPerAmp{halfStep * generator / divisor};
	return {generator * freeSpeed, config.generatorResistance + generator * speedPerAmp,
	        freeSpeed, speedPerAmp, supply};
}

bool RotaryConverter::advance(Port const &port, double const volts, double const amps, double const seconds, Energy &energy)
{
	auto const speed{port.SpeedAt(amps)};
	auto const nextSpeed{2 * speed - state.speed};
	auto const motorAmps{std::max(0.0, (port.motorVoltage - config.motorConstant * speed) / config.motorResistance)};
	auto const generatorEmf{config.generatorConstant * state.field * speed};
	auto const regulatorDrop{generatorEmf - volts - config.generatorResistance * amps};
	auto const kineticBefore{KineticEnergy()};
	// Integral field regulator with saturation. Once the drive is cut the field
	// decays, but the armature remains connected until the output switch opens.
	auto error{1 - volts / config.regulatedVoltage};
	if (excitation == ExcitationFault::regulatorLow)
		error = -1;
	if (excitation == ExcitationFault::regulatorHigh)
		error = 1;
	auto const powered{port.motorVoltage > 0 && excitation != ExcitationFault::fieldLoss};
	auto nextField{powered ? std::clamp(state.field + error * seconds / config.fieldTime, 0.0, 1.0)
	                       : state.field * std::exp(-seconds / config.fieldDecay)};
	// A vanishing exponential must not keep the legacy "voltage > 0" flag alive forever.
	if (!powered && config.generatorConstant * nextField * nextSpeed < 1e-6)
		nextField = 0;
	if (!RestoreSnapshot({nextSpeed, nextField}))
		return false;
	energy.inputJ += port.motorVoltage * motorAmps * seconds;
	energy.outputJ += volts * amps * seconds;
	energy.motorCopperJ += motorAmps * motorAmps * config.motorResistance * seconds;
	energy.generatorCopperJ += amps * amps * config.generatorResistance * seconds;
	energy.dragJ += config.drag * speed * speed * seconds;
	energy.limiterJ += std::max(0.0, regulatorDrop * amps) * seconds;
	energy.kineticChangeJ += KineticEnergy() - kineticBefore;
	return std::isfinite(energy.inputJ + energy.motorCopperJ + energy.generatorCopperJ + energy.dragJ + energy.limiterJ)
	    && std::isfinite(energy.outputJ);
}
} // namespace physics
