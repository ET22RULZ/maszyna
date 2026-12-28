/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/components/batterycondition.h"
#include "physics/components/batterythevenin.h"
#include "physics/components/storageport.h"

#include <cstddef>
#include <vector>

namespace physics
{

// A section keeps its own charge and RC polarization through changes of the contactors.
template <>
class StorageModel<StorageTechnology::leadAcid> : public StoragePort
{
  public:
	StorageModel() = default;
	explicit StorageModel(DischargeProtection const protection) : dischargeProtection{protection} {}

	using OcvPoint = thevenin::OcvPoint;

	struct Config
	{
		int sectionCount{}; // fixed for the life of a set, independent of the contactors
		int cellsPerSection{};
		double capacityAh{}; // one section
		double cellOhmicResistance{};
		double cellPolarizationResistance{};
		double timeConstant{};
		std::vector<OcvPoint> ocv;
		// Physical cell bounds apply even when the circuit owns the relays.
		double minCellVoltage{};
		double maxCellVoltage{};
		double continuousCurrent{}; // internal overload relay only
		double peakCurrent{};
		double overloadDelay{};
		double chargeCurrent{};
		double chargeEfficiency{1.0};
		double minSoc{}; // reserve of the internal relay, not a cell property
		double maxSoc{1.0};
		double resetCellVoltage{};
		double resetSoc{};
		double temperatureC{20.0};
		double resistanceTemperatureSlope{};
		BatteryThermal thermal;
	};
	Config config;

	struct SectionState
	{
		double chargeAh{};
		double polarizationVoltage{};
		double temperatureC{};
		double overloadTime{};
	};

	struct Snapshot
	{
		BatteryCondition condition;
		std::vector<SectionState> sections;
		Trip trip{Trip::none};
		double deliveredKwh{};
		double receivedKwh{};
		Point lastPoint;
		bool cellShorted{}; // one cell bypassed in the series bank
		std::optional<std::size_t> limitingSection; // zero-based physical section, latched until reset
	};

	[[nodiscard]] bool Initialize(double initialSoc);
	[[nodiscard]] bool Initialize(BatteryStart const &start);
	[[nodiscard]] BatteryCondition const &Condition() const { return state.condition; }
	[[nodiscard]] bool SetAmbientTemperature(double degrees) { return state.condition.SetAmbientTemperature(degrees); }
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
	[[nodiscard]] std::optional<std::size_t> LimitingSection() const { return state.limitingSection; }
	[[nodiscard]] bool CanSupply(Connection connection) const;

	// False means a rejected input or circuit, without advancing time. A protection trip is a valid result.
	[[nodiscard]] bool Evaluate(Input const &input, Result &result) const;
	[[nodiscard]] bool Update(Input const &input, Result &result);
	void OpenCircuit(Connection connection); // drop the load immediately, without advancing time
	void TripCircuit();
	[[nodiscard]] bool ResetProtection();

	[[nodiscard]] bool CellShorted() const { return state.cellShorted; }
	[[nodiscard]] Snapshot TakeSnapshot() const { return state; }
	[[nodiscard]] bool RestoreSnapshot(Snapshot const &snapshot);

  private:
	DischargeProtection dischargeProtection{DischargeProtection::internal};
	Snapshot state;
	[[nodiscard]] double capacityAh() const { return config.capacityAh * state.condition.capacitySOH; }
	[[nodiscard]] bool hasRelay() const { return dischargeProtection == DischargeProtection::internal; }
	[[nodiscard]] double reserveAh() const;
	[[nodiscard]] double resistanceFactor() const;
	[[nodiscard]] bool advanceTemperature(Result const &result, double dt);
	[[nodiscard]] double emf(SectionState const &section) const;
	[[nodiscard]] double sectionFraction(std::size_t index) const;
	[[nodiscard]] double stringResistance(int series) const;
	[[nodiscard]] double stringEmf(int first, int count) const;
	[[nodiscard]] double availableAh(Connection connection, double reserve) const;
	[[nodiscard]] double voltageMargin(SectionState const &section, double current, double dt, bool charging) const;
	[[nodiscard]] double sectionLimit(SectionState const &section, double dt, bool charging) const;
	[[nodiscard]] bool resolvePoint(Input const &input, Result &result) const;
	void checkSection(std::size_t index, Result &result) const;
	void readIdle(Connection connection, Point &point) const;
};

using LeadAcidBattery = StorageModel<StorageTechnology::leadAcid>;

} // namespace physics
