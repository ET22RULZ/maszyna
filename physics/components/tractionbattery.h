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

// A section keeps its own charge and polarization through changes of the contactors.
// Positive current leaves the battery. Voltages are in V, currents in A, resistances in ohms and time in s.
class TractionBattery
{
  public:
	enum class Mode { isolated, traction, charging };
	enum class Trip { none, empty, lowVoltage, overcurrent, overload, invalidCircuit };

	struct Connection
	{
		Mode mode{Mode::isolated};
		int sectionsInSeries{}; // zero when isolated, all sections for the external charger
	};

	struct OcvPoint
	{
		double soc{};
		double cellVoltage{};
	};

	struct Config
	{
		int sectionCount{}; // fixed for the life of a set, independent of the contactors
		int cellsPerSection{};
		double capacityAh{}; // one section
		double cellOhmicResistance{};
		double cellPolarizationResistance{};
		double timeConstant{};
		std::vector<OcvPoint> ocv;
		double minCellVoltage{};
		double maxCellVoltage{};
		double continuousCurrent{};
		double peakCurrent{};
		double overloadDelay{};
		double chargeCurrent{};
		double chargeEfficiency{1.0};
		double minSoc{};
		double maxSoc{1.0};
		double resetCellVoltage{};
		double resetSoc{};
		double temperatureC{20.0};
	};
	Config config;

	struct SectionState
	{
		double chargeAh{};
		double polarizationVoltage{};
		double temperatureC{};
		double overloadTime{};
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
		Trip trip{Trip::none};
		std::optional<std::size_t> limitingSection;
		bool chargeStopped{};
	};

	struct Snapshot
	{
		std::vector<SectionState> sections;
		Trip trip{Trip::none};
		double deliveredKwh{};
		double receivedKwh{};
		Point lastPoint;
	};

	[[nodiscard]] bool Initialize(double initialSoc);
	[[nodiscard]] int SectionCount() const;
	[[nodiscard]] bool ValidConnection(Connection connection) const;
	[[nodiscard]] int ParallelStrings(Connection connection) const;
	[[nodiscard]] bool Describe(Connection connection, Source &source) const;
	[[nodiscard]] Limits CurrentLimits(Connection connection, double dt) const;
	[[nodiscard]] double StateOfCharge() const;
	[[nodiscard]] double RemainingCapacityAh(Connection connection) const;
	[[nodiscard]] double UsableCapacityAh(Connection connection) const;
	[[nodiscard]] SectionState const &Section(std::size_t index) const { return state.sections.at(index); }
	[[nodiscard]] Point const &LastPoint() const { return state.lastPoint; }
	[[nodiscard]] double TerminalVoltage() const { return state.lastPoint.voltage; }
	[[nodiscard]] double Current() const { return state.lastPoint.current; }
	[[nodiscard]] Trip TripReason() const { return state.trip; }
	[[nodiscard]] bool CanSupply(Connection connection) const;

	// False means a rejected input or circuit, without advancing time. A protection trip is a valid result.
	[[nodiscard]] bool Evaluate(Input const &input, Result &result) const;
	[[nodiscard]] bool Update(Input const &input, Result &result);
	void TripCircuit();
	[[nodiscard]] bool ResetProtection();

	[[nodiscard]] Snapshot TakeSnapshot() const { return state; }
	[[nodiscard]] bool RestoreSnapshot(Snapshot const &snapshot);

  private:
	Snapshot state;
	[[nodiscard]] double cellOcv(double soc) const;
	[[nodiscard]] double emf(SectionState const &section) const;
	[[nodiscard]] double stringEmf(int first, int count) const;
	[[nodiscard]] double availableAh(Connection connection, double reserve) const;
	[[nodiscard]] double voltageMargin(SectionState const &section, double current, double dt, bool charging) const;
	[[nodiscard]] double sectionLimit(SectionState const &section, double dt, bool charging) const;
	[[nodiscard]] bool resolvePoint(Input const &input, Result &result) const;
	void checkSection(std::size_t index, Result &result) const;
	void readIdle(Connection connection, Point &point) const;
};

} // namespace physics
