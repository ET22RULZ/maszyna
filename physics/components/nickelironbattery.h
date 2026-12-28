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

namespace physics
{

// One fixed series string. The circuit sees a single section. Discharge current is positive.
class AlkalineBattery : public StoragePort
{
  public:
	explicit AlkalineBattery(DischargeProtection protection = DischargeProtection::external) : dischargeProtection{protection} {}

	struct Branch
	{
		double resistance{}; // ohm per cell at 20 C
		double seconds{};
	};

	struct Polarization
	{
		Branch fast;
		Branch slow;
	};

	struct Config
	{
		int cellCount{};
		double capacityAh{};
		std::vector<thevenin::OcvPoint> ocv;
		double cellOhmicResistance{};
		Polarization discharge;
		Polarization charge;
		double peakCurrent{};
		double chargeCurrent{};
		double minCellVoltage{};
		double maxCellVoltage{};
		double efficiencyEmpty{}; // coulombic efficiency, linearly interpolated in SoC
		double efficiencyFull{};
		double selfDischargePerDay{}; // fraction lost in 24 h at 20 C
		double temperatureC{20};
		double resistanceTemperatureSlope{}; // logarithmic increase per degree below 20 C
		double leakageTemperatureSlope{}; // logarithmic increase per degree above 20 C
		BatteryThermal thermal;
	};
	Config config;

	struct State
	{
		double chargeAh{};
		double fastVoltage{}; // signed polarization per cell
		double slowVoltage{};
	};

	struct Snapshot
	{
		BatteryCondition condition;
		int cellCount{};
		double capacityAh{};
		State cell;
		Trip trip{Trip::none};
		double deliveredKwh{};
		double receivedKwh{};
		Point lastPoint;
		bool cellShorted{}; // one cell bypassed in the series bank
	};

	[[nodiscard]] bool Initialize(double initialSoc);
	[[nodiscard]] bool Initialize(BatteryStart const &start);
	[[nodiscard]] BatteryCondition const &Condition() const { return state.condition; }
	[[nodiscard]] bool SetAmbientTemperature(double degrees) { return state.condition.SetAmbientTemperature(degrees); }
	[[nodiscard]] bool ValidConnection(Connection connection) const;
	[[nodiscard]] bool Describe(Connection connection, Source &source) const;
	[[nodiscard]] Limits CurrentLimits(Connection connection, double dt) const;
	[[nodiscard]] bool CanSupply(Connection connection) const;
	[[nodiscard]] bool Evaluate(Input const &input, Result &result) const;
	[[nodiscard]] bool Update(Input const &input, Result &result);
	void OpenCircuit(Connection connection);
	void TripCircuit();
	[[nodiscard]] bool ResetProtection();

	[[nodiscard]] double StateOfCharge() const { return ready ? state.cell.chargeAh / capacityAh() : 0; }
	[[nodiscard]] double RemainingCapacityAh(Connection connection) const;
	[[nodiscard]] double UsableCapacityAh(Connection connection) const;
	[[nodiscard]] Point const &LastPoint() const { return state.lastPoint; }
	[[nodiscard]] double TerminalVoltage() const { return state.lastPoint.voltage; }
	[[nodiscard]] double Current() const { return state.lastPoint.current; }
	[[nodiscard]] Trip TripReason() const { return state.trip; }
	[[nodiscard]] bool CellShorted() const { return state.cellShorted; }
	[[nodiscard]] Snapshot TakeSnapshot() const { return state; }
	[[nodiscard]] bool RestoreSnapshot(Snapshot const &snapshot);

  private:
	DischargeProtection dischargeProtection;
	bool ready{};
	double resistanceFactor{};
	double leakageRate{}; // per second
	[[nodiscard]] bool updateRates(BatteryCondition const &condition);
	[[nodiscard]] double unavailableAh() const;
	[[nodiscard]] double heatLoss(State const &start, double current, double seconds) const;
	[[nodiscard]] bool advanceTemperature(Result const &result, double dt);
	Snapshot state;
	[[nodiscard]] double capacityAh() const { return config.capacityAh * state.condition.capacitySOH; }

	[[nodiscard]] State predict(State const &start, double current, double dt) const;
	[[nodiscard]] double decayRate(double current) const;
	[[nodiscard]] double pulseEnergy(double current, double dt) const;
	[[nodiscard]] double cellOcv(double chargeAh) const;
	[[nodiscard]] double cellEmf(State const &cell) const;
	[[nodiscard]] int activeCells() const { return config.cellCount - static_cast<int>(state.cellShorted); }
	[[nodiscard]] double resistance() const;
	enum class Limit { none, capacity, voltage, current };
	[[nodiscard]] Limit limit(double current, double dt) const;
	[[nodiscard]] Limit pulse(double current, double &time) const;
	[[nodiscard]] bool evaluate(Input const &input, Result &result, State &next) const;
	void readPoint(Connection connection, double current, Point &point) const;
};

// Separate chemistries and saved states, sharing the two-RC equations.
// Each definition supplies its own OCV, charge acceptance, losses and time constants.
template <StorageTechnology Kind>
    requires (Kind == StorageTechnology::nickelIron || Kind == StorageTechnology::nickelCadmium)
class StorageModel<Kind> : public AlkalineBattery
{
  public:
	using AlkalineBattery::AlkalineBattery;
	struct Snapshot : AlkalineBattery::Snapshot {};
	[[nodiscard]] Snapshot TakeSnapshot() const { return {AlkalineBattery::TakeSnapshot()}; }
	[[nodiscard]] bool RestoreSnapshot(Snapshot const &saved) { return AlkalineBattery::RestoreSnapshot(saved); }
};

using NickelCadmiumBattery = StorageModel<StorageTechnology::nickelCadmium>;
using NickelIronBattery = StorageModel<StorageTechnology::nickelIron>;

} // namespace physics
