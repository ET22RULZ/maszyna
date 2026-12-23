/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace physics
{

// Values with equal endpoints are fixed. A vehicle ID is required for random draws.
struct BatteryStart
{
	struct Range
	{
		double low{1};
		double high{1};
	};

	Range soc;
	Range capacitySOH;   // remaining capacity / rated capacity, (0, 1]
	Range resistanceSOH; // aged resistance / new resistance, >= 1
	double sectionSocSpread{}; // maximum absolute deviation from the pack draw
	std::uint64_t scenarioSeed{};
	std::string_view vehicleId;
	double ambientC{20};
	std::optional<double> initialTemperatureC; // default to weather at scenario start

	[[nodiscard]] static BatteryStart Fixed(double soc, double temperatureC);
	[[nodiscard]] double SectionSoc(std::size_t section) const;
};

struct BatteryThermal
{
	double heatCapacity{}; // J/K for the whole battery, zero keeps the initial temperature
	double conductance{}; // W/K to ambient
	double coldCapacitySlope{}; // fraction of capacity unavailable per K below 20 C

	[[nodiscard]] bool Valid() const;
	// Constant power giving the same final temperature as the decaying RC loss.
	[[nodiscard]] double PolarizationLoss(double volts, double amps, double ohms, double tau, double seconds) const;
};

struct BatteryCondition
{
	double capacitySOH{1};
	double resistanceSOH{1};
	double temperatureC{20};
	double ambientC{20};

	[[nodiscard]] bool Initialize(BatteryStart const &start);
	[[nodiscard]] bool Valid() const;
	[[nodiscard]] bool SetAmbientTemperature(double degrees);
	[[nodiscard]] double ResistanceFactor(double slope) const;
	[[nodiscard]] double UnavailableAh(double ratedAh, BatteryThermal const &thermal) const;
	void Advance(BatteryThermal const &thermal, double watts, double seconds);
};

} // namespace physics
