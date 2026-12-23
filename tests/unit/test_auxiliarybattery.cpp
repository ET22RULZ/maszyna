#include "doctest.h"
#include "physics/components/auxiliarybattery.h"

#include <cmath>
#include <concepts>
#include <limits>

namespace
{
using Battery = physics::AuxiliaryBattery;
using Mode = Battery::Mode;
using Trip = Battery::Trip;
using doctest::Approx;

using Technology = physics::StorageTechnology;
static_assert(std::same_as<Battery, physics::AuxiliaryBatteryFor<Technology::leadAcid>>);
static_assert(physics::SupportedStorage<Technology::nickelIron>);
static_assert(!std::same_as<Battery, physics::AuxiliaryBatteryFor<Technology::nickelIron>>);

constexpr Battery::Connection load{Mode::discharge, 1};
constexpr Battery::Connection charger{Mode::charging, 1};

// Synthetic 24 V pack with a 20% reserve and a 30% reset setting on the traction relay.
Battery::Config definition()
{
	Battery::Config config;
	config.sectionCount = 1;
	config.cellsPerSection = 12;
	config.capacityAh = 10;
	config.cellOhmicResistance = 0.01;
	config.cellPolarizationResistance = 0.001;
	config.timeConstant = 10;
	config.ocv = {{0, 2}, {1, 2.1}};
	config.minCellVoltage = 1.8;
	config.maxCellVoltage = 2.5;
	config.continuousCurrent = 5;
	config.peakCurrent = 40;
	config.overloadDelay = 2;
	config.chargeCurrent = 10;
	config.chargeEfficiency = 0.9;
	config.minSoc = 0.2;
	config.resetSoc = 0.3;
	config.resetCellVoltage = 1.95;
	return config;
}
} // namespace

TEST_CASE("auxiliary battery: reserve and reset belong to the traction and starter circuits")
{
	Battery aux;
	physics::TractionBattery traction;
	physics::StarterBattery starter;
	aux.config = definition();
	traction.config = aux.config;
	starter.config = aux.config;
	REQUIRE(aux.Initialize(0.1));
	REQUIRE(traction.Initialize(0.1));
	REQUIRE(starter.Initialize(0.1));
	CHECK(traction.TripReason() == Trip::empty);
	CHECK(starter.TripReason() == Trip::empty);
	CHECK_FALSE(traction.CanSupply(load));
	CHECK_FALSE(starter.CanSupply(load));
	CHECK(aux.TripReason() == Trip::none);
	CHECK(aux.UsableCapacityAh(load) == Approx(1));
	CHECK(aux.CurrentLimits(load, 3600).discharge == Approx(1));
	Battery::Result step;
	REQUIRE(aux.Update({load, 1, 1800}, step));
	CHECK(aux.StateOfCharge() == Approx(0.05));
	CHECK(traction.StateOfCharge() == Approx(0.1));
	CHECK(starter.StateOfCharge() == Approx(0.1));
}

TEST_CASE("auxiliary battery: an empty pack can recharge and supply a load without a relay reset")
{
	Battery aux;
	aux.config = definition();
	REQUIRE(aux.Initialize(0));
	SUBCASE("depleted partway through a step")
	{
		REQUIRE(aux.Initialize(0.25));
		Battery::Result step;
		REQUIRE(aux.Evaluate({load, 5, 2000}, step));
		CHECK(step.appliedTime == Approx(1800));
		CHECK(aux.StateOfCharge() == Approx(0.25));
		REQUIRE(aux.Update({load, 5, 2000}, step));
		CHECK(step.appliedTime == Approx(1800));
		CHECK(step.trip == Trip::empty);
		CHECK(step.limitingSection == 0);
		CHECK(aux.Current() == 0);
		CHECK(aux.Section(0).chargeAh == Approx(0));
		CHECK(aux.TakeSnapshot().deliveredKwh == Approx(23.7 * 5 * 1800 / 3.6e6));
	}
	SUBCASE("empty at startup")
	{
		CHECK(aux.StateOfCharge() == 0);
	}
	CHECK_FALSE(aux.CanSupply(load));
	CHECK(aux.TripReason() == Trip::none);
	CHECK_FALSE(aux.LimitingSection().has_value());
	CHECK(aux.CurrentLimits(charger, 360).charge == Approx(10));
	Battery::Result charge;
	REQUIRE(aux.Update({charger, -10, 360}, charge));
	CHECK(aux.StateOfCharge() == Approx(0.09));
	CHECK(aux.CanSupply(load));
	REQUIRE(aux.Update({load, 1, 360}, charge));
	CHECK(aux.StateOfCharge() == Approx(0.08));
}

TEST_CASE("auxiliary battery: physical limits stop only the affected pulse")
{
	Battery aux;
	aux.config = definition();
	REQUIRE(aux.Initialize(0.5));
	Battery::Result step;
	SUBCASE("voltage sag")
	{
		REQUIRE(aux.Update({load, 30, 1}, step));
		CHECK(step.trip == Trip::lowVoltage);
	}
	SUBCASE("peak current")
	{
		REQUIRE(aux.Update({load, 41, 1}, step));
		CHECK(step.trip == Trip::overcurrent);
	}
	CHECK(step.appliedTime == 0);
	CHECK(aux.TripReason() == Trip::none);
	CHECK(aux.StateOfCharge() == Approx(0.5));
	REQUIRE(aux.Update({load, 10, 10}, step));
	CHECK(step.appliedTime == 10);
	CHECK(step.trip == Trip::none);
	CHECK(aux.Section(0).overloadTime == 0);
	CHECK(aux.CurrentLimits(load, 10).discharge > 10);
}

TEST_CASE("auxiliary battery: isolation preserves charge, polarization relaxes and wiring faults stay latched")
{
	Battery aux;
	aux.config = definition();
	REQUIRE(aux.Initialize(0.5));
	Battery::Result step;
	REQUIRE(aux.Update({load, 2, 10}, step));
	auto const saved{aux.TakeSnapshot()};
	aux.OpenCircuit({});
	REQUIRE(aux.Update({{}, 0, 10}, step));
	CHECK(aux.Current() == 0);
	CHECK(aux.Section(0).chargeAh == saved.sections[0].chargeAh);
	CHECK(aux.Section(0).polarizationVoltage < saved.sections[0].polarizationVoltage);
	REQUIRE(aux.RestoreSnapshot(saved));
	CHECK(aux.Current() == 2);
	aux.TripCircuit();
	CHECK_FALSE(aux.CanSupply(load));
	CHECK(aux.CurrentLimits(charger, 1).charge == 0);
	CHECK_FALSE(aux.Update({charger, -1, 1}, step));
	CHECK_FALSE(aux.ResetProtection());
	CHECK(aux.TripReason() == Trip::invalidCircuit);
}

TEST_CASE("auxiliary battery: no relay settings required, physical bounds still apply")
{
	Battery aux;
	aux.config = definition();
	aux.config.minSoc = 0;
	aux.config.resetSoc = 0;
	aux.config.resetCellVoltage = 0;
	aux.config.minCellVoltage = 0;
	aux.config.continuousCurrent = 0;
	aux.config.overloadDelay = 0;
	REQUIRE(aux.Initialize(0.5));
	CHECK(aux.CurrentLimits(load, 1).discharge == Approx(40));
	physics::TractionBattery traction;
	traction.config = aux.config;
	CHECK_FALSE(traction.Initialize(0.5));

	auto saved{aux.TakeSnapshot()};
	saved.trip = Trip::empty;
	CHECK_FALSE(aux.RestoreSnapshot(saved));
	saved.trip = Trip::none;
	saved.sections[0].overloadTime = 1;
	CHECK_FALSE(aux.RestoreSnapshot(saved));
	CHECK(aux.CanSupply(load));

	aux.config.peakCurrent = 0;
	CHECK_FALSE(aux.Initialize(0.5));
	aux.config = definition();
	aux.config.minCellVoltage = -1;
	CHECK_FALSE(aux.Initialize(0.5));
	aux.config = definition();
	aux.config.maxSoc = 0;
	CHECK_FALSE(aux.Initialize(0.5));
}

TEST_CASE("auxiliary battery: rounding at the end of discharge cannot restore current availability")
{
	Battery aux;
	aux.config = definition();
	REQUIRE(aux.Initialize(0.19));
	Battery::Result step;
	REQUIRE(aux.Update({load, 3, 2400}, step));
	CHECK(step.appliedTime == Approx(2280));
	CHECK(step.trip == Trip::empty);
	CHECK(aux.RemainingCapacityAh(load) == 0);
	CHECK_FALSE(aux.CanSupply(load));
}

TEST_CASE("auxiliary battery: independent health factors change capacity and load sag")
{
	Battery aux;
	aux.config = definition();
	physics::BatteryStart start;
	start.soc = {0.5, 0.5};
	start.capacitySOH = {0.8, 0.8};
	REQUIRE(aux.Initialize(start));
	CHECK(aux.StateOfCharge() == Approx(0.5));
	CHECK(aux.RemainingCapacityAh(load) == Approx(4));
	Battery::Result step;
	REQUIRE(aux.Evaluate({load, 5, 1}, step));
	auto const volts{step.point.voltage};
	start.capacitySOH = {1, 1};
	start.resistanceSOH = {1.5, 1.5};
	REQUIRE(aux.Initialize(start));
	CHECK(aux.RemainingCapacityAh(load) == Approx(5));
	REQUIRE(aux.Evaluate({load, 5, 1}, step));
	CHECK(volts - step.point.voltage == Approx(0.3));
}

TEST_CASE("auxiliary battery: stable per-vehicle draws, independent streams and section spread")
{
	Battery aux;
	aux.config = definition();
	aux.config.sectionCount = 4;
	physics::BatteryStart start;
	start.soc = {0.6, 0.9};
	start.capacitySOH = {0.7, 1};
	start.resistanceSOH = {1, 1.8};
	start.scenarioSeed = 42;
	CHECK_FALSE(aux.Initialize(start));
	start.vehicleId = "EU07-001";
	REQUIRE(aux.Initialize(start));
	auto const original{aux.TakeSnapshot()};
	auto const base{aux.StateOfCharge()};
	CHECK(base >= 0.6);
	CHECK(base <= 0.9);
	CHECK(aux.Section(3).chargeAh == aux.Section(0).chargeAh);
	CHECK(aux.Condition().capacitySOH >= 0.7);
	CHECK(aux.Condition().capacitySOH <= 1);
	CHECK(aux.Condition().resistanceSOH >= 1);
	CHECK(aux.Condition().resistanceSOH <= 1.8);
	start.vehicleId = "EU07-002";
	REQUIRE(aux.Initialize(start));
	CHECK(aux.StateOfCharge() != base);
	CHECK(aux.Condition().capacitySOH != original.condition.capacitySOH);
	start.vehicleId = "EU07-001";
	++start.scenarioSeed;
	REQUIRE(aux.Initialize(start));
	CHECK(aux.Condition().resistanceSOH != original.condition.resistanceSOH);
	--start.scenarioSeed;
	REQUIRE(aux.Initialize(start));
	CHECK(aux.StateOfCharge() == base);
	CHECK(aux.Condition().capacitySOH == original.condition.capacitySOH);
	start.sectionSocSpread = 0.04;
	REQUIRE(aux.Initialize(start));
	CHECK(aux.Condition().resistanceSOH == original.condition.resistanceSOH);
	CHECK(aux.Section(3).chargeAh != aux.Section(0).chargeAh);
	for (int i = 0; i < aux.SectionCount(); ++i)
		CHECK(std::abs(aux.Section(i).chargeAh / (10 * aux.Condition().capacitySOH) - base) <= 0.04);
	auto const spread{aux.TakeSnapshot()};
	start.soc = {base, base};
	REQUIRE(aux.Initialize(start));
	CHECK(aux.Section(3).chargeAh == Approx(spread.sections[3].chargeAh));
}

TEST_CASE("auxiliary battery: cold charge is inaccessible until warm and is never created")
{
	Battery aux;
	aux.config = definition();
	aux.config.thermal = {1000, 10, 0.01};
	aux.config.resistanceTemperatureSlope = 0.02;
	auto start{physics::BatteryStart::Fixed(0.2, -10)};
	REQUIRE(aux.Initialize(start));
	CHECK(aux.Condition().temperatureC == -10);
	CHECK(aux.UsableCapacityAh(load) == 0);
	CHECK(aux.RemainingCapacityAh(load) == Approx(2));
	CHECK_FALSE(aux.CanSupply(load));
	Battery::Result step;
	REQUIRE(aux.Update({load, 1, 5}, step));
	CHECK(step.appliedTime == 0);
	CHECK(aux.RemainingCapacityAh(load) == Approx(2));
	REQUIRE(aux.SetAmbientTemperature(20));
	REQUIRE(aux.Update({{}, 0, 100}, step));
	CHECK(aux.Condition().temperatureC == Approx(20 - 30 / std::exp(1.0)));
	CHECK(aux.Section(0).temperatureC == aux.Condition().temperatureC);
	CHECK(aux.UsableCapacityAh(load) == Approx(2 - 3 / std::exp(1.0)));
	CHECK(aux.StateOfCharge() == Approx(0.2));
	CHECK(aux.CanSupply(load));
	REQUIRE(aux.Evaluate({load, 2, 1}, step));
	auto const cold{step.point.voltage};
	REQUIRE(aux.Update({{}, 0, 3600}, step));
	REQUIRE(aux.Evaluate({load, 2, 1}, step));
	CHECK(step.point.voltage > cold);
	CHECK(aux.UsableCapacityAh(load) == Approx(2));
}

TEST_CASE("auxiliary battery: heat uses each parallel string current and only the loaded interval")
{
	Battery aux;
	aux.config = definition();
	aux.config.sectionCount = 2;
	aux.config.cellPolarizationResistance = 0;
	aux.config.thermal = {1000, 0, 0};
	REQUIRE(aux.Initialize(0.01));
	Battery::Result step;
	REQUIRE(aux.Evaluate({load, 10, 100}, step));
	CHECK(aux.Condition().temperatureC == 20);
	REQUIRE(aux.Update({load, 10, 100}, step));
	CHECK(step.appliedTime == Approx(72));
	CHECK(aux.Condition().temperatureC == Approx(20 + 2 * 5 * 5 * 0.12 * 72 / 1000));
	CHECK(aux.UsableCapacityAh(load) == 0);
	REQUIRE(aux.Update({{Mode::charging, 2}, -5, 10}, step));
	CHECK(aux.Condition().temperatureC == Approx(20 + 2 * 5 * 5 * 0.12 * 82 / 1000));
}

TEST_CASE("auxiliary battery: restoring a warm worn battery reproduces the next pulse")
{
	Battery aux;
	aux.config = definition();
	aux.config.thermal = {1000, 3, 0.005};
	aux.config.resistanceTemperatureSlope = 0.015;
	auto start{physics::BatteryStart::Fixed(0.75, -5)};
	start.initialTemperatureC = 12;
	start.capacitySOH = {0.75, 0.75};
	start.resistanceSOH = {1.2, 1.2};
	REQUIRE(aux.Initialize(start));
	Battery::Result step;
	REQUIRE(aux.Update({load, 3, 60}, step));
	auto const saved{aux.TakeSnapshot()};
	REQUIRE(aux.Update({load, 5, 30}, step));
	auto const expected{aux.TakeSnapshot()};
	REQUIRE(aux.Initialize(1));
	REQUIRE(aux.RestoreSnapshot(saved));
	REQUIRE(aux.Update({load, 5, 30}, step));
	CHECK(aux.Condition().temperatureC == expected.condition.temperatureC);
	CHECK(aux.Condition().ambientC == -5);
	CHECK(aux.TerminalVoltage() == expected.lastPoint.voltage);
	CHECK(aux.Section(0).chargeAh == expected.sections[0].chargeAh);
	CHECK(aux.TakeSnapshot().deliveredKwh == expected.deliveredKwh);
}

TEST_CASE("auxiliary battery: invalid health and thermal data cannot corrupt a running battery")
{
	Battery aux;
	aux.config = definition();
	REQUIRE(aux.Initialize(0.6));
	auto const saved{aux.TakeSnapshot()};
	physics::BatteryStart start;
	start.vehicleId = "test";
	SUBCASE("decreasing interval") { start.soc = {0.6, 0.4}; }
	SUBCASE("no capacity") { start.capacitySOH = {0, 0}; }
	SUBCASE("negative wear") { start.resistanceSOH = {0.9, 1}; }
	SUBCASE("invalid ambient") { start.ambientC = -274; }
	SUBCASE("invalid section spread") { start.sectionSocSpread = -0.5; }
	SUBCASE("invalid cooling") { aux.config.thermal = {0, 10, 0}; }
	CHECK_FALSE(aux.Initialize(start));
	CHECK_FALSE(aux.SetAmbientTemperature(-300));
	auto invalid{saved};
	invalid.condition.capacitySOH = 0.1;
	CHECK_FALSE(aux.RestoreSnapshot(invalid));
	invalid = saved;
	invalid.condition.temperatureC = std::numeric_limits<double>::quiet_NaN();
	CHECK_FALSE(aux.RestoreSnapshot(invalid));
	CHECK(aux.Condition().temperatureC == 20);
	CHECK(aux.StateOfCharge() == Approx(0.6));
}

TEST_CASE("auxiliary battery: cooling weights early RC losses correctly during a long stop")
{
	Battery aux;
	aux.config = definition();
	aux.config.thermal = {200, 2, 0};
	REQUIRE(aux.Initialize(0.7));
	Battery::Result step;
	REQUIRE(aux.Update({load, 10, 30}, step));
	auto fine{aux};
	REQUIRE(aux.Update({{}, 0, 1000}, step));
	for (int tick = 0; tick < 1000; ++tick)
		REQUIRE(fine.Update({{}, 0, 1}, step));
	CHECK(aux.Condition().temperatureC == Approx(fine.Condition().temperatureC).epsilon(1e-10));
}
