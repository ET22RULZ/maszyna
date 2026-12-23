#include "doctest.h"
#include "physics/components/auxiliarybattery.h"

#include <cmath>
#include <limits>

namespace
{
using Battery = physics::AuxiliaryBatteryFor<physics::StorageTechnology::nickelIron>;
using Mode = Battery::Mode;
using Trip = Battery::Trip;
using doctest::Approx;
constexpr Battery::Connection load{Mode::discharge, 1};
constexpr Battery::Connection charger{Mode::charging, 1};

// EU07 reference: 72 cells, C5 = 60 Ah, 1.2 V mean and 1.0 V end of discharge.
// Other parameters are estimates for testing, not a measured 4G 60H model. See docs/nickeliron.md.
Battery::Config reference()
{
	Battery::Config c;
	c.cellCount = 72;
	c.capacityAh = 60;
	c.ocv = {{0, 1.105}, {0.05, 1.23}, {0.2, 1.28}, {0.5, 1.318}, {0.8, 1.33}, {1, 1.385}};
	c.cellOhmicResistance = 0.00325;
	c.discharge = {{0.0025, 15}, {0.003, 140}};
	c.charge = {{0.005, 15}, {0.01025, 187}};
	c.peakCurrent = 80;
	c.chargeCurrent = 25;
	c.minCellVoltage = 1;
	c.maxCellVoltage = 1.8;
	c.efficiencyEmpty = 0.95;
	c.efficiencyFull = 0.55;
	c.selfDischargePerDay = 0.01;
	c.resistanceTemperatureSlope = 0.015;
	c.leakageTemperatureSlope = 0.04;
	return c;
}

Battery pack(double const soc)
{
	Battery battery;
	battery.config = reference();
	REQUIRE(battery.Initialize(soc));
	return battery;
}
} // namespace

TEST_CASE("NiFe: EU07 C5 discharge, end voltage and recovery without a relay reset")
{
	auto aux{pack(1)};
	Battery::Result step;
	double seconds{};
	double voltSeconds{};
	double lastLoaded{};
	for (int tick = 0; tick < 18100; ++tick)
	{
		REQUIRE(aux.Update({load, 12, 1}, step));
		if (step.appliedTime > 0)
			lastLoaded = step.point.voltage;
		seconds += step.appliedTime;
		voltSeconds += step.point.voltage * step.appliedTime;
		if (step.limitingSection)
			break;
	}
	CAPTURE(seconds);
	CAPTURE(lastLoaded);
	CAPTURE(voltSeconds / seconds);
	CHECK(step.limitingSection == 0);
	CHECK(seconds == Approx(18000).epsilon(0.002));
	CHECK(voltSeconds / seconds == Approx(86.4).epsilon(0.002));
	CHECK(lastLoaded == Approx(72).epsilon(0.001));
	CHECK(aux.StateOfCharge() == Approx(0).epsilon(1e-8));
	CHECK(aux.TripReason() == Trip::none);
	CHECK(aux.Current() == 0);
	REQUIRE(aux.Update({charger, -10, 60}, step));
	CHECK(aux.StateOfCharge() > 0);
	CHECK(aux.CanSupply(load));
}

TEST_CASE("NiFe: 10 and 15 A charging, lower acceptance near full and no overcharge")
{
	for (double const amps : {10.0, 15.0})
	{
		auto low{pack(0.25)};
		auto high{pack(0.85)};
		Battery::Result step;
		REQUIRE(low.Update({charger, -amps, 600}, step));
		REQUIRE(high.Update({charger, -amps, 600}, step));
		CHECK(low.StateOfCharge() - 0.25 > high.StateOfCharge() - 0.85);
		CHECK(high.StateOfCharge() > 0.85);
		REQUIRE(high.Evaluate({charger, -amps, 1}, step));
		CHECK(step.point.voltage / 72 >= 1.4);
		CHECK(step.point.voltage / 72 <= 1.8);
		CHECK(high.TakeSnapshot().receivedKwh > 0);
		REQUIRE(high.Update({charger, -amps, 7200}, step));
		CHECK(step.chargeStopped);
		CHECK(step.appliedTime < 7200);
		CHECK(high.StateOfCharge() <= 1);
		CHECK(high.StateOfCharge() > 0.99);
		CHECK(high.Current() == 0);
		CHECK(high.CanSupply(load));
	}
}

TEST_CASE("NiFe: fast and slow polarization relax in isolation, probes and snapshots preserve both")
{
	auto aux{pack(0.6)};
	Battery::Result step;
	REQUIRE(aux.Evaluate({load, 12, 60}, step));
	REQUIRE(step.source.segments.size() == 1);
	auto const &segment{step.source.segments.front()};
	CHECK(step.point.voltage == Approx(segment.emf - 12 * segment.resistance));
	CHECK(aux.StateOfCharge() == Approx(0.6));
	CHECK(aux.TakeSnapshot().deliveredKwh == 0);
	REQUIRE(aux.Update({load, 12, 60}, step));
	auto const saved{aux.TakeSnapshot()};
	CHECK(saved.cell.fastVoltage == Approx(0.03 * (1 - std::exp(-4.0))));
	CHECK(saved.cell.slowVoltage == Approx(0.036 * (1 - std::exp(-60.0 / 140))));
	aux.OpenCircuit(load);
	auto const start{aux.TerminalVoltage()};
	REQUIRE(aux.Update({{}, 0, 60}, step));
	CHECK(aux.TerminalVoltage() == 0);
	CHECK(aux.LastPoint().sections.front().terminalVoltage > start);
	auto const rest{aux.TakeSnapshot()};
	CHECK(rest.cell.fastVoltage == Approx(saved.cell.fastVoltage * std::exp(-4.0)));
	CHECK(rest.cell.slowVoltage == Approx(saved.cell.slowVoltage * std::exp(-60.0 / 140)));
	CHECK(rest.deliveredKwh == saved.deliveredKwh);
	REQUIRE(aux.RestoreSnapshot(saved));
	REQUIRE(aux.Update({{}, 0, 60}, step));
	CHECK(aux.TakeSnapshot().cell.chargeAh == rest.cell.chargeAh);
	CHECK(aux.TakeSnapshot().cell.fastVoltage == rest.cell.fastVoltage);
	CHECK(aux.TakeSnapshot().cell.slowVoltage == rest.cell.slowVoltage);
}

TEST_CASE("NiFe: self-discharge and ohmic sag reflect the configured temperature")
{
	auto warm{pack(1)};
	Battery cold;
	cold.config = reference();
	cold.config.temperatureC = -10;
	REQUIRE(cold.Initialize(1));
	Battery::Result step;
	REQUIRE(warm.Evaluate({load, 12, 0}, step));
	auto const volts{step.point.voltage};
	REQUIRE(cold.Evaluate({load, 12, 0}, step));
	CHECK(step.point.voltage < volts);
	REQUIRE(warm.Update({{}, 0, 86400}, step));
	REQUIRE(cold.Update({{}, 0, 86400}, step));
	CHECK(warm.StateOfCharge() == Approx(0.99));
	CHECK(cold.StateOfCharge() > warm.StateOfCharge());
	CHECK(warm.TakeSnapshot().deliveredKwh == 0);
}

TEST_CASE("NiFe: a voltage limit before exhaustion leaves usable charge")
{
	auto aux{pack(0.5)};
	Battery::Result step;
	auto const limit{aux.CurrentLimits(load, 600).discharge};
	CHECK(limit > 12);
	CHECK(limit < 40);
	REQUIRE(aux.Evaluate({load, limit, 600}, step));
	CHECK(step.appliedTime == 600);
	REQUIRE(aux.Update({load, 40, 7200}, step));
	CHECK(step.trip == Trip::lowVoltage);
	CHECK(step.appliedTime > 0);
	CHECK(step.appliedTime < 600);
	CHECK(aux.StateOfCharge() > 0.4);
	CHECK(aux.CanSupply(load));
	auto charged{pack(0.95)};
	REQUIRE(charged.Update({charger, -25, 7200}, step));
	CHECK(step.chargeStopped);
	CHECK(step.trip == Trip::none);
	CHECK(charged.StateOfCharge() <= 1);
}

TEST_CASE("NiFe: a full cell cannot accept rounding residues and can still supply current")
{
	Battery aux;
	aux.config = reference();
	aux.config.selfDischargePerDay = 0;
	REQUIRE(aux.Initialize(0.9));
	Battery::Result step;
	REQUIRE(aux.Update({charger, -10, 7200}, step));
	CHECK(step.chargeStopped);
	CHECK(aux.StateOfCharge() == 1);
	CHECK(aux.CurrentLimits(charger, 0).charge == 0);
	CHECK(aux.CanSupply(load));
}

TEST_CASE("NiFe: constant-current state is independent of step subdivision")
{
	for (auto const amps : {-15.0, 12.0})
	{
		auto one{pack(0.5)};
		auto many{one};
		auto const connection{amps > 0 ? load : charger};
		Battery::Result step;
		REQUIRE(one.Update({connection, amps, 600}, step));
		for (int i = 0; i < 600; ++i)
			REQUIRE(many.Update({connection, amps, 1}, step));
		CHECK(one.StateOfCharge() == Approx(many.StateOfCharge()).epsilon(1e-10));
		one.OpenCircuit(load);
		many.OpenCircuit(load);
		CHECK(one.TerminalVoltage() == Approx(many.TerminalVoltage()).epsilon(1e-10));
	}
}

TEST_CASE("NiFe: invalid data and connections cannot advance the model")
{
	Battery aux;
	Battery::Result step;
	CHECK_FALSE(aux.Evaluate({load, 1, 1}, step));
	aux.config = reference();
	aux.config.charge.fast.seconds = 0;
	CHECK_FALSE(aux.Initialize(1));
	aux.config = reference();
	aux.config.ocv[2].soc = 0;
	CHECK_FALSE(aux.Initialize(1));
	aux.config = reference();
	aux.config.selfDischargePerDay = 1;
	CHECK_FALSE(aux.Initialize(1));
	aux.config = reference();
	aux.config.efficiencyFull = 1;
	CHECK_FALSE(aux.Initialize(1));
	aux.config = reference();
	CHECK_FALSE(aux.Initialize(-0.1));
	REQUIRE(aux.Initialize(0.5));
	CHECK_FALSE(aux.Update({{Mode::discharge, 2}, 1, 1}, step));
	CHECK_FALSE(aux.Update({{}, 1, 1}, step));
	CHECK_FALSE(aux.Update({load, -1, 1}, step));
	CHECK_FALSE(aux.Update({charger, 1, 1}, step));
	CHECK_FALSE(aux.Update({load, 1, -1}, step));
	CHECK_FALSE(aux.Update({load, std::numeric_limits<double>::quiet_NaN(), 1}, step));
	auto saved{aux.TakeSnapshot()};
	saved.cell.fastVoltage = std::numeric_limits<double>::infinity();
	CHECK_FALSE(aux.RestoreSnapshot(saved));
	CHECK(aux.StateOfCharge() == 0.5);
	REQUIRE(aux.Update({load, 81, 1}, step));
	CHECK(step.appliedTime == 0);
	CHECK(step.trip == Trip::overcurrent);
	CHECK(aux.CanSupply(load));
	aux.TripCircuit();
	CHECK_FALSE(aux.Update({charger, -1, 1}, step));
	CHECK_FALSE(aux.ResetProtection());
}

TEST_CASE("NiFe: long charge and discharge pulses integrate energy across OCV breakpoints")
{
	for (auto const amps : {-15.0, 12.0})
	{
		auto one{pack(amps < 0 ? 0.02 : 0.98)};
		auto many{one};
		auto const connection{amps > 0 ? load : charger};
		Battery::Result step;
		REQUIRE(one.Update({connection, amps, 15000}, step));
		for (int i = 0; i < 250; ++i)
			REQUIRE(many.Update({connection, amps, 60}, step));
		CHECK(one.TakeSnapshot().deliveredKwh == Approx(many.TakeSnapshot().deliveredKwh).epsilon(1e-9));
		CHECK(one.TakeSnapshot().receivedKwh == Approx(many.TakeSnapshot().receivedKwh).epsilon(1e-9));
	}
}

TEST_CASE("NiFe: snapshots reject a different string and rejected pulses still allow self-discharge")
{
	auto aux{pack(0.5)};
	auto other{aux};
	other.config.cellCount = 24;
	REQUIRE(other.Initialize(0.5));
	CHECK_FALSE(other.RestoreSnapshot(aux.TakeSnapshot()));
	other.config = reference();
	other.config.capacityAh = 120;
	REQUIRE(other.Initialize(0.5));
	CHECK_FALSE(other.RestoreSnapshot(aux.TakeSnapshot()));
	Battery::Result step;
	REQUIRE(aux.Update({charger, -26, 60}, step));
	CHECK(step.appliedTime == 0);
	CHECK(step.chargeStopped);
	CHECK(aux.TakeSnapshot().receivedKwh == 0);
	CHECK(aux.StateOfCharge() < 0.5);
	CHECK(other.StateOfCharge() == 0.5);
}

TEST_CASE("NiFe: a charge voltage limit precedes full capacity and the remaining time is idle")
{
	auto aux{pack(0.7)};
	Battery::Result step;
	auto const limit{aux.CurrentLimits(charger, 2400).charge};
	CHECK(limit > 15);
	CHECK(limit < 25);
	REQUIRE(aux.Evaluate({charger, -limit, 2400}, step));
	CHECK_FALSE(step.chargeStopped);
	REQUIRE(aux.Update({charger, -25, 7200}, step));
	CHECK(step.chargeStopped);
	CHECK(step.appliedTime > 0);
	CHECK(step.appliedTime < 2400);
	CHECK(aux.StateOfCharge() == Approx(0.827).epsilon(0.002));
	CHECK(aux.Current() == 0);
	CHECK(aux.CanSupply(load));
}

TEST_CASE("NiFe: an initially empty string charges without a reset even below 20 percent")
{
	auto aux{pack(0)};
	CHECK_FALSE(aux.CanSupply(load));
	CHECK(aux.CurrentLimits(charger, 60).charge > 0);
	Battery::Result step;
	REQUIRE(aux.Update({charger, -10, 60}, step));
	CHECK(aux.StateOfCharge() > 0);
	CHECK(aux.StateOfCharge() < 0.2);
	REQUIRE(aux.Update({load, 1, 1}, step));
	CHECK(step.appliedTime == 1);
	CHECK(aux.TripReason() == Trip::none);
}

TEST_CASE("NiFe and lead-acid auxiliary models use their own charge and idle laws on the same duty")
{
	// Synthetic 24 V, 60 Ah strings. Only the cell models differ between the two runs.
	physics::AuxiliaryBattery lead;
	auto &c{lead.config};
	c.sectionCount = 1;
	c.cellsPerSection = 12;
	c.capacityAh = 60;
	c.ocv = {{0, 2}, {1, 2.1}};
	c.cellOhmicResistance = 0.003;
	c.cellPolarizationResistance = 0.001;
	c.timeConstant = 10;
	c.minCellVoltage = 1.8;
	c.maxCellVoltage = 2.5;
	c.peakCurrent = 80;
	c.chargeCurrent = 25;
	c.chargeEfficiency = 0.9;
	Battery nickel;
	nickel.config = reference();
	nickel.config.cellCount = 20;
	REQUIRE(lead.Initialize(0.5));
	REQUIRE(nickel.Initialize(0.5));

	Battery::Result step;
	REQUIRE(lead.Update({charger, -10, 600}, step));
	CHECK(step.appliedTime == 600);
	REQUIRE(nickel.Update({charger, -10, 600}, step));
	CHECK(step.appliedTime == 600);
	auto const charged{nickel.StateOfCharge()};
	CHECK(lead.StateOfCharge() == Approx(0.525));
	CHECK(charged > 0.5);
	CHECK(charged < lead.StateOfCharge());

	REQUIRE(lead.Update({{}, 0, 86400}, step));
	REQUIRE(nickel.Update({{}, 0, 86400}, step));
	CHECK(lead.StateOfCharge() == Approx(0.525));
	CHECK(nickel.StateOfCharge() == Approx(charged * 0.99));
}
