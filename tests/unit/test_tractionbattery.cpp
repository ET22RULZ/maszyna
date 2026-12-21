#include "doctest.h"
#include "physics/components/tractionbattery.h"

#include <algorithm>
#include <cmath>
#include <concepts>
#include <limits>

namespace
{
using Battery = physics::TractionBattery;
using Mode = Battery::Mode;
using doctest::Approx;

using Role = physics::StorageRole;
using Technology = physics::StorageTechnology;

static_assert(physics::SupportedStorage<Technology::leadAcid>);
static_assert(!physics::SupportedStorage<Technology::nickelCadmium>);
static_assert(!physics::SupportedStorage<Technology::lithiumIon>);
static_assert(!physics::SupportedStorage<Technology::lithiumTitanate>);
static_assert(!physics::SupportedStorage<Technology::supercapacitor>);
static_assert(Battery::role == Role::traction && Battery::technology == Technology::leadAcid);
static_assert(physics::AuxiliaryBattery::role == Role::auxiliary);
static_assert(physics::StarterBattery::role == Role::starter);
static_assert(Mode::traction == Mode::discharge);

template <class Destination, class Source>
concept CanRestore = requires(Destination &destination, Source const &source)
{
	{ destination.RestoreSnapshot(source.TakeSnapshot()) } -> std::same_as<bool>;
};

static_assert(CanRestore<Battery, Battery>);
static_assert(!CanRestore<Battery, physics::AuxiliaryBattery>);
static_assert(!CanRestore<physics::AuxiliaryBattery, physics::StarterBattery>);
static_assert(!CanRestore<physics::StarterBattery, Battery>);

// Artificial section: 180 V open circuit, 20 milliohms in series and a 10 milliohm polarization resistance.
Battery definition(int const count)
{
	Battery battery;
	auto &config{battery.config};
	config.sectionCount = count;
	config.cellsPerSection = 90;
	config.capacityAh = 760;
	config.cellOhmicResistance = 0.02 / 90;
	config.cellPolarizationResistance = 0.01 / 90;
	config.timeConstant = 20;
	config.ocv = {{0, 2}, {1, 2}};
	config.minCellVoltage = 1.5;
	config.maxCellVoltage = 2.5;
	config.resetCellVoltage = 1.8;
	config.resetSoc = 0.05;
	config.continuousCurrent = 800;
	config.peakCurrent = 1200;
	config.overloadDelay = 5;
	config.chargeCurrent = 150;
	config.chargeEfficiency = 0.9;
	return battery;
}

Battery::Connection traction(int const series)
{
	return {Mode::traction, series};
}
} // namespace

TEST_CASE("traction battery: each divisor of the actual section count is a possible string length")
{
	for (int const count : {1, 2, 3, 4, 5, 6, 8, 12, 17, 64})
	{
		auto battery{definition(count)};
		REQUIRE(battery.Initialize(1));
		CHECK(battery.SectionCount() == count);
		for (int series = 1; series <= count; ++series)
		{
			auto const connection{traction(series)};
			if (count % series != 0)
			{
				CHECK_FALSE(battery.ValidConnection(connection));
				continue;
			}
			auto const parallel{count / series};
			CHECK(battery.ParallelStrings(connection) == parallel);
			CHECK(battery.RemainingCapacityAh(connection) == Approx(760.0 * parallel));
			Battery::Result trial;
			REQUIRE(battery.Evaluate({connection, 300, 10}, trial));
			REQUIRE(trial.source.segments.size() == 1);
			CHECK(trial.source.noLoadVoltage == Approx(180.0 * series));
			CHECK(trial.source.segments.front().resistance == Approx(0.02 * series / parallel));
			CHECK(trial.point.voltage == Approx(series * (180.0 - 6.0 / parallel)));
			REQUIRE(trial.point.sections.size() == static_cast<std::size_t>(count));
			for (auto const &section : trial.point.sections)
				CHECK(section.current == Approx(300.0 / parallel));
		}
		CHECK(battery.StateOfCharge() == Approx(1));
		CHECK(battery.TakeSnapshot().deliveredKwh == 0);
	}
}

TEST_CASE("traction battery: the four EPA42 running circuits draw different section currents")
{
	struct Case
	{
		int series;
		double current;
		double voltage;
		double sectionCurrent;
	};
	for (auto const &example : {Case{1, 300, 178.5, 75}, Case{2, 300, 354, 150}, Case{4, 300, 696, 300}, Case{4, 600, 672, 600}})
	{
		auto battery{definition(4)};
		REQUIRE(battery.Initialize(1));
		Battery::Result step;
		REQUIRE(battery.Update({traction(example.series), example.current, 10}, step));
		CHECK(battery.TerminalVoltage() == Approx(example.voltage));
		CHECK(battery.Section(3).chargeAh == Approx(760 - example.sectionCurrent * 10 / 3600));
		CHECK(battery.Section(0).polarizationVoltage == Approx(0.01 * example.sectionCurrent * (1 - std::exp(-0.5))));
		CHECK(battery.TakeSnapshot().deliveredKwh == Approx(example.voltage * example.current * 10 / 3.6e6));
	}
}

TEST_CASE("traction battery: changing from 3S2P to 2S3P keeps the states in physical order")
{
	auto battery{definition(6)};
	REQUIRE(battery.Initialize(1));
	auto saved{battery.TakeSnapshot()};
	for (std::size_t i = 0; i < saved.sections.size(); ++i)
		saved.sections[i].chargeAh = 700.0 - 50.0 * static_cast<double>(i);
	saved.sections.back().polarizationVoltage = 6;
	REQUIRE(battery.RestoreSnapshot(saved));
	CHECK(battery.RemainingCapacityAh(traction(3)) == Approx(600 + 450));
	CHECK(battery.RemainingCapacityAh(traction(2)) == Approx(650 + 550 + 450));
	Battery::Result step;
	REQUIRE(battery.Update({traction(3), 60, 2}, step));
	CHECK(step.point.voltage == Approx(540 - 60 * 0.06));
	CHECK(step.point.sections[2].current == Approx(60));
	CHECK(step.point.sections[5].current == 0);
	CHECK(battery.Section(5).chargeAh == Approx(450));
	CHECK(battery.Section(5).polarizationVoltage == Approx(6 * std::exp(-0.1)));
	auto const before{battery.TakeSnapshot()};
	REQUIRE(battery.Update({traction(2), 120, 0}, step));
	REQUIRE(battery.Evaluate({traction(2), 120, 1}, step));
	CHECK(step.point.sections[4].current == 0);
	CHECK(step.point.sections[5].current == 0);
	CHECK(step.point.sections[0].current + step.point.sections[2].current == Approx(120));
	for (std::size_t i = 0; i < before.sections.size(); ++i)
	{
		CHECK(battery.Section(i).chargeAh == before.sections[i].chargeAh);
		CHECK(battery.Section(i).polarizationVoltage == before.sections[i].polarizationVoltage);
	}
}

TEST_CASE("traction battery: more than four different parallel voltages and a blocked diode")
{
	auto battery{definition(8)};
	battery.config.peakCurrent = 120;
	battery.config.continuousCurrent = 120;
	REQUIRE(battery.Initialize(1));
	auto saved{battery.TakeSnapshot()};
	for (std::size_t i = 0; i < saved.sections.size(); ++i)
		saved.sections[i].polarizationVoltage = 7.0 - static_cast<double>(i);
	REQUIRE(battery.RestoreSnapshot(saved));
	Battery::Result trial;
	REQUIRE(battery.Evaluate({traction(1), 150, 0.1}, trial));
	CHECK(trial.source.segments.size() == 8);
	CHECK(trial.point.voltage == Approx(178));
	CHECK(trial.point.sections.front().current == 0);
	CHECK(trial.point.sections.back().current == Approx(100));
	CHECK(battery.CurrentLimits(traction(1), 0).discharge == Approx(120 + 70 + 20));
}

TEST_CASE("traction battery: invalid counts and connections cannot change the active set")
{
	CHECK_FALSE(definition(-1).Initialize(1));
	CHECK_FALSE(definition(0).Initialize(1));
	auto battery{definition(4)};
	REQUIRE(battery.Initialize(0.75));
	Battery::Result step;
	for (int const series : {-1, 0, 3, 5})
	{
		CHECK_FALSE(battery.Update({traction(series), 100, 1}, step));
		CHECK_FALSE(battery.CanSupply(traction(series)));
		CHECK(battery.ParallelStrings(traction(series)) == 0);
	}
	CHECK_FALSE(battery.Update({{Mode::charging, 2}, -50, 1}, step));
	CHECK_FALSE(battery.Update({traction(2), -50, 1}, step));
	CHECK_FALSE(battery.Update({{}, 1, 1}, step));
	CHECK_FALSE(battery.Update({traction(4), 50, -1}, step));
	CHECK_FALSE(battery.Update({traction(4), std::numeric_limits<double>::quiet_NaN(), 1}, step));
	CHECK(battery.StateOfCharge() == Approx(0.75));
	CHECK(battery.TripReason() == Battery::Trip::none);
}

TEST_CASE("traction battery: first exhausted section ends the pulse and the rest of dt is idle")
{
	auto battery{definition(7)};
	REQUIRE(battery.Initialize(1));
	auto saved{battery.TakeSnapshot()};
	saved.sections.back().chargeAh = 0.05;
	REQUIRE(battery.RestoreSnapshot(saved));
	Battery::Result step;
	REQUIRE(battery.Update({traction(7), 360, 1}, step));
	CHECK(step.trip == Battery::Trip::empty);
	CHECK(step.limitingSection == 6);
	CHECK(step.appliedTime == Approx(0.5));
	CHECK(battery.Current() == 0);
	CHECK(battery.Section(6).chargeAh == Approx(0));
	CHECK(battery.Section(0).polarizationVoltage == Approx(3.6 * (1 - std::exp(-0.025)) * std::exp(-0.025)));
	CHECK_FALSE(battery.CanSupply(traction(1)));
	CHECK_FALSE(battery.ResetProtection());
}

TEST_CASE("traction battery: a charger feeds the full series string and stops at the fullest section")
{
	auto battery{definition(6)};
	REQUIRE(battery.Initialize(0.5));
	auto saved{battery.TakeSnapshot()};
	saved.sections[4].chargeAh = 759.1;
	REQUIRE(battery.RestoreSnapshot(saved));
	Battery::Connection const charger{Mode::charging, 6};
	CHECK(battery.CurrentLimits(charger, 72).charge == Approx(50));
	Battery::Result step;
	REQUIRE(battery.Update({charger, -100, 72}, step));
	CHECK(step.chargeStopped);
	CHECK(step.limitingSection == 4);
	CHECK(step.appliedTime == Approx(36));
	CHECK(battery.Section(4).chargeAh == Approx(760));
	CHECK(battery.Section(1).chargeAh == Approx(380.9));
	CHECK(battery.TakeSnapshot().receivedKwh == Approx(1092 * 100 * 36.0 / 3.6e6));
}

TEST_CASE("traction battery: snapshots reject mismatched lengths and resume a timed overload")
{
	auto battery{definition(6)};
	REQUIRE(battery.Initialize(1));
	Battery::Result step;
	REQUIRE(battery.Update({traction(6), 900, 2}, step));
	auto resumed{definition(6)};
	REQUIRE(resumed.Initialize(0.5));
	auto wrongSize{definition(4)};
	REQUIRE(wrongSize.Initialize(0.5));
	CHECK_FALSE(resumed.RestoreSnapshot(wrongSize.TakeSnapshot()));
	auto truncated{battery.TakeSnapshot()};
	truncated.lastPoint.sections.pop_back();
	CHECK_FALSE(resumed.RestoreSnapshot(truncated));
	CHECK(resumed.StateOfCharge() == Approx(0.5));
	REQUIRE(resumed.RestoreSnapshot(battery.TakeSnapshot()));
	REQUIRE(resumed.Update({traction(6), 900, 4}, step));
	CHECK(step.trip == Battery::Trip::overload);
	CHECK(step.appliedTime == Approx(3));
	CHECK(resumed.ResetProtection());
	REQUIRE(resumed.Update({traction(6), 1250, 1}, step));
	CHECK(step.trip == Battery::Trip::overcurrent);
	CHECK(step.appliedTime == 0);
}

TEST_CASE("traction battery: voltage and polarization limit the current of each string")
{
	auto battery{definition(6)};
	battery.config.minCellVoltage = 170.0 / 90;
	battery.config.resetCellVoltage = 175.0 / 90;
	REQUIRE(battery.Initialize(1));
	CHECK(battery.CurrentLimits(traction(3), 0).discharge == Approx(1000));
	CHECK(battery.CurrentLimits(traction(3), 10).discharge == Approx(2 * 417.80355535));
	Battery::Result step;
	REQUIRE(battery.Update({traction(3), 900, 10}, step));
	CHECK(step.trip == Battery::Trip::lowVoltage);
	CHECK(step.appliedTime == Approx(-20 * std::log(1.0 - 1.0 / 4.5)));
}

TEST_CASE("traction battery: unequal strings conserve power at a diode threshold")
{
	auto battery{definition(6)};
	REQUIRE(battery.Initialize(1));
	auto saved{battery.TakeSnapshot()};
	saved.sections[2].polarizationVoltage = 1.2;
	saved.sections[5].polarizationVoltage = 2.4;
	REQUIRE(battery.RestoreSnapshot(saved));
	Battery::Result trial;
	for (double const current : {89.99, 90.0, 90.01})
	{
		REQUIRE(battery.Evaluate({traction(2), current, 1}, trial));
		auto const &point{trial.point};
		double power{};
		double total{};
		for (std::size_t i = 0; i < point.sections.size(); i += 2)
		{
			auto const &first{point.sections[i]};
			auto const &second{point.sections[i + 1]};
			CHECK(first.current == second.current);
			CHECK(first.current >= 0);
			total += first.current;
			power += first.current * (first.terminalVoltage + second.terminalVoltage);
		}
		CHECK(total == Approx(current));
		CHECK(power == Approx(current * point.voltage));
		CHECK(point.sections[5].current == Approx(std::max(0.0, (current - 90) / 3)).scale(1));
	}
}

TEST_CASE("traction battery: repeated trials leave all sections alone and isolation permits relaxation")
{
	auto battery{definition(12)};
	battery.config.minSoc = 0.1;
	battery.config.resetSoc = 0.15;
	battery.config.ocv = {{0, 1.7}, {0.5, 2.0}, {1, 2.1}};
	REQUIRE(battery.Initialize(0.75));
	auto const connection{traction(4)};
	CHECK(battery.UsableCapacityAh(connection) == Approx(3 * 760 * 0.65));
	Battery::Result step;
	Battery::Input const input{connection, 300, 10};
	for (int attempt = 0; attempt < 100; ++attempt)
		REQUIRE(battery.Evaluate(input, step));
	CHECK(step.source.noLoadVoltage == Approx(4 * 90 * 2.05));
	auto const predicted{step.point.voltage};
	CHECK(battery.Section(11).polarizationVoltage == 0);
	CHECK(battery.StateOfCharge() == Approx(0.75));
	CHECK(battery.TakeSnapshot().deliveredKwh == 0);
	REQUIRE(battery.Update(input, step));
	CHECK(battery.TerminalVoltage() == predicted);
	auto const before{battery.Section(11)};
	REQUIRE(battery.Update({{}, 0, 20}, step));
	CHECK(battery.TerminalVoltage() == 0);
	CHECK(battery.Current() == 0);
	CHECK(battery.Section(11).chargeAh == before.chargeAh);
	CHECK(battery.Section(11).polarizationVoltage == Approx(before.polarizationVoltage / std::exp(1.0)));
	CHECK(battery.LastPoint().sections[11].terminalVoltage > 0);
}

TEST_CASE("traction battery: invalid electrical definitions are rejected before initialization")
{
	auto battery{definition(2)};
	battery.config.ocv = {{0, 2}, {0.5, 2}, {0.5, 2.1}, {1, 2.2}};
	CHECK_FALSE(battery.Initialize(1));
	battery.config.ocv = {{0, 2}, {1, 2}};
	battery.config.cellOhmicResistance = 0;
	CHECK_FALSE(battery.Initialize(1));
	CHECK_FALSE(battery.ValidConnection(traction(1)));
	CHECK_FALSE(definition(2).Initialize(1.1));
}

TEST_CASE("traction battery: roundoff at the current limit does not trip the conducting strings")
{
	auto battery{definition(4)};
	battery.config.peakCurrent = 120;
	battery.config.continuousCurrent = 120;
	REQUIRE(battery.Initialize(1));
	auto saved{battery.TakeSnapshot()};
	saved.sections[3].polarizationVoltage = 4;
	REQUIRE(battery.RestoreSnapshot(saved));
	Battery::Result trial;
	auto const limit{battery.CurrentLimits(traction(1), 1).discharge};
	CHECK(limit == Approx(360));
	REQUIRE(battery.Evaluate({traction(1), limit, 1}, trial));
	CHECK(trial.trip == Battery::Trip::none);
	CHECK(trial.appliedTime == 1);
	REQUIRE(battery.Evaluate({traction(1), limit + 0.001, 1}, trial));
	CHECK(trial.trip == Battery::Trip::overcurrent);
}

TEST_CASE("energy storage: loads and protection belong to one role even with identical pack definitions")
{
	auto mainPack{definition(1)};
	physics::AuxiliaryBattery auxiliary;
	physics::StarterBattery starter;
	auxiliary.config = mainPack.config;
	starter.config = mainPack.config;
	REQUIRE(mainPack.Initialize(0.75));
	REQUIRE(auxiliary.Initialize(0.5));
	REQUIRE(starter.Initialize(1));

	physics::StoragePort::Connection const load{Mode::discharge, 1};
	physics::StoragePort::Result step;
	REQUIRE(auxiliary.Update({load, 100, 36}, step));
	CHECK(auxiliary.Section(0).chargeAh == Approx(379));
	CHECK(auxiliary.Section(0).polarizationVoltage > 0);
	CHECK(mainPack.Section(0).polarizationVoltage == 0);
	CHECK(starter.Section(0).polarizationVoltage == 0);

	REQUIRE(starter.Update({load, 1300, 1}, step));
	CHECK(starter.TripReason() == Battery::Trip::overcurrent);
	CHECK_FALSE(starter.CanSupply(load));
	CHECK(auxiliary.CanSupply(load));
	CHECK(mainPack.CanSupply(load));
	CHECK(mainPack.StateOfCharge() == Approx(0.75));
	CHECK(mainPack.TakeSnapshot().deliveredKwh == 0);
	CHECK(starter.StateOfCharge() == 1);
	CHECK(auxiliary.TakeSnapshot().deliveredKwh > 0);
}

TEST_CASE("energy storage: one port serves a fixed auxiliary pack and a switchable traction pack")
{
	auto mainPack{definition(4)};
	physics::AuxiliaryBattery auxiliary;
	auxiliary.config = definition(1).config;
	auxiliary.config.cellsPerSection = 12;
	REQUIRE(mainPack.Initialize(1));
	REQUIRE(auxiliary.Initialize(0.5));

	physics::StoragePort::Source source;
	physics::StoragePort::Connection const load{Mode::discharge, 1};
	REQUIRE(auxiliary.Describe(load, source));
	CHECK(source.noLoadVoltage == Approx(24));
	CHECK_FALSE(auxiliary.ValidConnection(traction(4)));
	REQUIRE(mainPack.Describe(traction(4), source));
	CHECK(source.noLoadVoltage == Approx(720));
	REQUIRE(mainPack.Describe(load, source));
	CHECK(source.noLoadVoltage == Approx(180));

	auto const saved{auxiliary.TakeSnapshot()};
	physics::StoragePort::Result step;
	REQUIRE(auxiliary.Update({{Mode::charging, 1}, -100, 36}, step));
	CHECK(auxiliary.Section(0).chargeAh == Approx(380.9));
	REQUIRE(auxiliary.RestoreSnapshot(saved));
	CHECK(auxiliary.StateOfCharge() == Approx(0.5));
	CHECK(mainPack.StateOfCharge() == 1);
}
