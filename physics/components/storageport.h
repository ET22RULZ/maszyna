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
#include <optional>
#include <vector>

namespace physics
{

enum class StorageRole { traction, auxiliary, starter };
enum class StorageTechnology { leadAcid, nickelCadmium, lithiumIon, lithiumTitanate, supercapacitor, nickelIron };

// The electrical circuit sees the terminals, not the model's internal state or capacity units.
// Positive current leaves the store. Voltages are in V, currents in A, resistances in ohms and time in s.
struct StoragePort
{
	// Keep the original Mode::traction spelling for callers of TractionBattery.
	enum class Mode { isolated, discharge, charging, traction = discharge };
	// External protection leaves relay settings and reset logic to the vehicle circuit.
	enum class DischargeProtection { internal, external };
	enum class Trip { none, empty, lowVoltage, overcurrent, overload, invalidCircuit };

	struct Connection
	{
		Mode mode{Mode::isolated};
		int sectionsInSeries{}; // zero when isolated, all sections for the external charger
	};

	struct SectionReading
	{
		double openCircuitVoltage{};
		double terminalVoltage{};
		double current{};
	};

	struct Segment
	{
		double emf{};
		double resistance{};
		double lowerVoltage{};
		double upperVoltage{};
	};

	struct Source
	{
		std::vector<Segment> segments;
		double noLoadVoltage{};
	};

	struct Limits
	{
		double discharge{};
		double charge{};
	};

	struct Input
	{
		Connection connection;
		double current{}; // total at the terminals
		double dt{};
	};

	struct Point
	{
		double voltage{};
		double current{};
		std::vector<SectionReading> sections; // physical order, even when some strings do not conduct
	};

	// Reuse a result between steps to keep its allocated storage. The point is the sample under load,
	// LastPoint() is the reading after a possible trip. Update accounts for the whole dt in either case.
	struct Result
	{
		Source source;
		Point point;
		double appliedTime{};
		Trip trip{Trip::none}; // cause of this discharge stopping, even when no relay latches it
		std::optional<std::size_t> limitingSection;
		bool chargeStopped{};
	};
};

// Only explicitly implemented technologies have a model. No implicit lead-acid fallback.
template <StorageTechnology>
class StorageModel;

} // namespace physics
