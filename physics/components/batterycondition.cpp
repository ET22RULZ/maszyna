/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/batterycondition.h"

#include <algorithm>
#include <cmath>

namespace physics
{
namespace
{
bool validTemperature(double const degrees)
{
	return std::isfinite(degrees) && degrees > -273.15;
}

bool validRange(BatteryStart::Range const range)
{
	return std::isfinite(range.low) && std::isfinite(range.high) && range.low <= range.high;
}

// Stable byte order and mapping across standard libraries. Each parameter has its own
// draw so fixing one of them does not reshuffle the others or consume the simulator RNG.
double draw(BatteryStart const &start, BatteryStart::Range const range, std::uint64_t const stream)
{
	if (range.low == range.high)
		return range.low;
	auto key{start.scenarioSeed ^ UINT64_C(14695981039346656037)};
	for (unsigned char const byte : start.vehicleId)
		key = (key ^ byte) * UINT64_C(1099511628211);
	// SplitMix64 output function.
	key += UINT64_C(0x9e3779b97f4a7c15) * (stream + 1);
	key = (key ^ (key >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
	key = (key ^ (key >> 27)) * UINT64_C(0x94d049bb133111eb);
	key ^= key >> 31;
	return std::lerp(range.low, range.high, static_cast<double>(key >> 11) * 0x1.0p-53);
}
} // namespace

BatteryStart BatteryStart::Fixed(double const soc, double const temperatureC)
{
	BatteryStart start;
	start.soc = {soc, soc};
	start.ambientC = temperatureC;
	return start;
}

double BatteryStart::SectionSoc(std::size_t const section) const
{
	auto const base{draw(*this, soc, 0)};
	auto const delta{draw(*this, {-sectionSocSpread, sectionSocSpread}, section + 3)};
	return std::clamp(base + delta, 0.0, 1.0);
}

bool BatteryThermal::Valid() const
{
	return std::isfinite(heatCapacity) && heatCapacity >= 0 && std::isfinite(conductance) && conductance >= 0
	    && (heatCapacity > 0 || conductance == 0) && std::isfinite(coldCapacitySlope) && coldCapacitySlope >= 0;
}

bool BatteryCondition::Initialize(BatteryStart const &start)
{
	if (!validRange(start.soc) || start.soc.low < 0 || start.soc.high > 1 || !validRange(start.capacitySOH)
	    || start.capacitySOH.low <= 0 || start.capacitySOH.high > 1 || !validRange(start.resistanceSOH)
	    || start.resistanceSOH.low < 1 || !std::isfinite(start.sectionSocSpread)
	    || start.sectionSocSpread < 0 || start.sectionSocSpread > 1)
		return false;
	if (start.vehicleId.empty() && (start.soc.low != start.soc.high || start.capacitySOH.low != start.capacitySOH.high
	    || start.resistanceSOH.low != start.resistanceSOH.high || start.sectionSocSpread > 0))
		return false;
	capacitySOH = draw(start, start.capacitySOH, 1);
	resistanceSOH = draw(start, start.resistanceSOH, 2);
	ambientC = start.ambientC;
	temperatureC = start.initialTemperatureC.value_or(ambientC);
	return Valid();
}

bool BatteryCondition::Valid() const
{
	return capacitySOH > 0 && capacitySOH <= 1 && std::isfinite(resistanceSOH) && resistanceSOH >= 1
	    && validTemperature(temperatureC) && validTemperature(ambientC);
}

bool BatteryCondition::SetAmbientTemperature(double const degrees)
{
	if (!validTemperature(degrees))
		return false;
	ambientC = degrees;
	return true;
}

double BatteryCondition::ResistanceFactor(double const slope) const
{
	if (slope == 0)
		return resistanceSOH;
	return resistanceSOH * std::exp(slope * (20 - temperatureC));
}

double BatteryCondition::UnavailableAh(double const ratedAh, BatteryThermal const &thermal) const
{
	// Cooling locks away part of the stored charge. Warming releases it without adding Ah.
	return ratedAh * capacitySOH * std::clamp((20 - temperatureC) * thermal.coldCapacitySlope, 0.0, 1.0);
}

void BatteryCondition::Advance(BatteryThermal const &thermal, double const watts, double const seconds)
{
	if (thermal.heatCapacity == 0 || seconds == 0)
		return;
	auto const duration{seconds / thermal.heatCapacity};
	if (thermal.conductance == 0)
	{
		temperatureC += watts * duration;
		return;
	}
	auto const fraction{-std::expm1(-thermal.conductance * duration)};
	temperatureC = std::lerp(temperatureC, ambientC, fraction) + watts * (fraction / thermal.conductance);
}

double BatteryThermal::PolarizationLoss(double const volts, double const amps, double const ohms, double const tau,
                                        double const seconds) const
{
	if (ohms == 0 || seconds == 0 || heatCapacity == 0)
		return 0;
	auto const target{amps * ohms};
	auto const delta{volts - target};
	auto const cooling{conductance * (seconds / heatCapacity)};
	// Weight exp(-x*t) by exp(-cooling*(1-t)) on [0,1]. Factoring out the
	// slower exponential handles equal time constants and avoids overflow.
	auto const mean = [](double x) { return x == 0 ? 1.0 : -std::expm1(-x) / x; };
	auto const weight = [cooling, mean](double x) {
		return std::exp(-std::min(x, cooling)) * mean(std::abs(x - cooling)) / mean(cooling);
	};
	auto const x{seconds / tau};
	auto const square{target * target + delta * (2 * target * weight(x) + delta * weight(2 * x))};
	return std::max(0.0, square) / ohms;
}
} // namespace physics
