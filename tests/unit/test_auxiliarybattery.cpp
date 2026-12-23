#include "doctest.h"
#include "physics/components/auxiliarybattery.h"

#include <concepts>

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
