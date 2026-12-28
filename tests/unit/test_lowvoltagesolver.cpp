#include "doctest.h"
#include "physics/components/lowvoltage.h"

#include <algorithm>
#include <map>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace
{
using Circuit = physics::LowVoltageCircuit;
using Bus = physics::LowVoltageBus;
using Lead = physics::AuxiliaryBattery;
using Nickel = physics::AuxiliaryBatteryFor<physics::StorageTechnology::nickelIron>;
using doctest::Approx;

// Constant OCV and no polarization isolate network integration from cell dynamics.
Lead lead(double const soc = 0.5)
{
	Lead battery;
	auto &c{battery.config};
	c.sectionCount = 1;
	c.cellsPerSection = 50;
	c.capacityAh = 60;
	c.ocv = {{0, 2}, {1, 2}};
	c.cellOhmicResistance = 0.002;
	c.timeConstant = 10;
	c.peakCurrent = 80;
	c.chargeCurrent = 25;
	c.chargeEfficiency = 0.9;
	c.minCellVoltage = 1.7;
	c.maxCellVoltage = 2.45;
	REQUIRE(battery.Initialize(soc));
	return battery;
}
} // namespace

TEST_CASE("nn solver: the converter supplies 40 A and the battery the remaining 15 A")
{
	Circuit net;
	auto const pack{net.AddBattery(lead())};
	auto const converter{net.AddSource(Bus::converter, 110, 0.1)};
	REQUIRE(pack);
	REQUIRE(converter);
	REQUIRE(net.LimitSource(*converter, 40));
	REQUIRE(net.Connect(Bus::converter, Bus::control, 0.02));
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.02));
	REQUIRE(net.AddCurrentLoad(Bus::control, 55, 60));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(*converter) == Approx(40));
	CHECK(net.Current(*pack) == Approx(15));
	CHECK(net.Reading(Bus::control).voltage == Approx(98.2));
	auto const &battery{std::get<Lead>(net.BatteryAt(*pack))};
	CHECK(battery.StateOfCharge() == Approx(0.5 - 15.0 / (3600 * 60)).epsilon(1e-10));
	CHECK(battery.TakeSnapshot().deliveredKwh == Approx(98.5 * 15 / 3.6e6).epsilon(1e-10));
}

TEST_CASE("nn solver: converter takes the load and charges the battery with the surplus")
{
	Circuit net;
	auto const pack{net.AddBattery(lead())};
	auto const converter{net.AddSource(Bus::control, 110, 0.1)};
	REQUIRE(pack);
	REQUIRE(converter);
	REQUIRE(net.LimitSource(*converter, 25));
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(net.AddCurrentLoad(Bus::control, 10, 50));
	REQUIRE(net.Update(true, 0.5));
	CHECK(net.Current(*converter) == Approx(25));
	CHECK(net.Current(*pack) == Approx(-15));
	auto const &balance{net.LastBalance()};
	CHECK(balance.maxResidual < 1e-8);
	CHECK(balance.batteryJ == Approx(-15 * 101.5 * 0.5));
	CHECK(balance.wireJ == Approx(15 * 15 * 0.1 * 0.5));
	CHECK(balance.sourceJ + balance.batteryJ == Approx(balance.wireJ + balance.loadJ).epsilon(1e-9));
	auto const &battery{std::get<Lead>(net.BatteryAt(*pack))};
	CHECK(battery.TakeSnapshot().receivedKwh == Approx(-balance.batteryJ / 3.6e6).epsilon(1e-12));
	CHECK(battery.RemainingCapacityAh({Lead::Mode::discharge, 1}) == Approx(30 + 0.9 * 15 * 0.5 / 3600).epsilon(1e-10));
}

TEST_CASE("nn solver: constant power selects the upper voltage root and settles before fuse checks")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 100, 1));
	auto const equipment{net.AddPowerLoad(Bus::control, 1600, 40, 21)};
	REQUIRE(equipment);
	REQUIRE(net.Update(true, 1));
	CHECK(net.LastBalance().iterations > 1);
	CHECK(net.Reading(Bus::control).voltage == Approx(80));
	CHECK(net.Current(*equipment) == Approx(20));
	CHECK_FALSE(net.FuseBlown(*equipment));
	CHECK(net.LastBalance().loadJ == Approx(1600));
	CHECK(net.LastBalance().sourceJ == Approx(1600));
}

TEST_CASE("nn solver: converter overload and reverse isolation work without a battery")
{
	Circuit net;
	auto const source{net.AddSource(Bus::control, 110, 0.05)};
	REQUIRE(source);
	REQUIRE(net.LimitSource(*source, 40));
	REQUIRE(net.AddLoad(Bus::control, 2));
	REQUIRE(net.Update(false, 1));
	CHECK(net.Current(*source) == Approx(40));
	CHECK(net.Reading(Bus::control).voltage == Approx(80));
	CHECK(net.LastBalance().sourceJ == Approx(3200));
	REQUIRE(net.AddSource(Bus::control, 120, 0.1));
	REQUIRE(net.Update(false, 0.1));
	CHECK(net.Current(*source) == 0);
	CHECK(net.Reading(Bus::control).voltage == Approx(120 * 2 / 2.1));
}

TEST_CASE("nn solver: current overload just beyond the converter limit enters the resistive region")
{
	Circuit net;
	auto const source{net.AddSource(Bus::converter, 110, 0.05)};
	REQUIRE(source);
	REQUIRE(net.LimitSource(*source, 40));
	REQUIRE(net.AddCurrentLoad(Bus::converter, 40.1, 60));
	REQUIRE(net.Update(false, 0.1));
	CHECK(net.Reading(Bus::converter).voltage == Approx(60 * 40 / 40.1));
	CHECK(net.Current(*source) == Approx(40));
}

TEST_CASE("nn solver: simultaneous switch events have no intermediate energy or fuse pulse")
{
	Circuit net;
	auto const pack{net.AddBattery(lead())};
	auto const link{net.Connect(Bus::battery, Bus::control, 0.1, 12)};
	auto const first{net.AddLoad(Bus::control, 9.8)};
	auto const second{net.AddLoad(Bus::control, 19.8)};
	REQUIRE(pack);
	REQUIRE(link);
	REQUIRE(first);
	REQUIRE(second);
	REQUIRE(net.SetEnabled(*second, false));
	std::array const events{Circuit::SwitchEvent{0.003, *second, true}, Circuit::SwitchEvent{0.003, *first, false},
	                        Circuit::SwitchEvent{0.008, *link, false}};
	REQUIRE(net.Update(true, 0.01, events));
	CHECK(net.LastBalance().intervals == 3);
	CHECK_FALSE(net.FuseBlown(*link));
	CHECK(net.Reading(Bus::control).voltage == 0);
	CHECK(net.Current(*pack) == 0);
	CHECK(net.LastBalance().loadJ == Approx(0.003 * 10 * 98 + 0.005 * 5 * 99));
	auto const &battery{std::get<Lead>(net.BatteryAt(*pack))};
	CHECK(battery.RemainingCapacityAh({Lead::Mode::discharge, 1}) == Approx(30 - 0.055 / 3600).epsilon(1e-12));
}

TEST_CASE("nn solver: a switch at step end changes the published readings only")
{
	Circuit net;
	auto const pack{net.AddBattery(lead())};
	auto const load{net.AddLoad(Bus::battery, 9.9)};
	REQUIRE(pack);
	REQUIRE(load);
	std::array const off{Circuit::SwitchEvent{0.01, *load, false}};
	REQUIRE(net.Update(true, 0.01, off));
	CHECK(net.Current(*pack) == 0);
	CHECK(net.LastBalance().batteryJ == Approx(9.9));
	CHECK(net.Reading(Bus::battery).voltage == Approx(100));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.LastBalance().batteryJ == 0);
}

TEST_CASE("nn solver: a failed later interval rolls back energy, switching and fuse trips")
{
	Circuit net;
	auto const pack{net.AddBattery(lead())};
	auto const shorted{net.AddLoad(Bus::battery, 2, 20)};
	auto const load{net.AddPowerLoad(Bus::battery, 300, 60)};
	REQUIRE(pack);
	REQUIRE(shorted);
	REQUIRE(load);
	REQUIRE(net.AddLoad(Bus::battery, 20));
	REQUIRE(net.SetEnabled(*load, false));
	std::array const events{Circuit::SwitchEvent{0.005, *load, true}};
	CHECK_FALSE(net.Update(true, 0.01, events, 1));
	CHECK_FALSE(net.FuseBlown(*shorted));
	CHECK(net.LastBalance().intervals == 0);
	CHECK(std::get<Lead>(net.BatteryAt(*pack)).StateOfCharge() == 0.5);
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.FuseBlown(*shorted));
	CHECK(net.Current(*load) == 0);
	auto const &battery{std::get<Lead>(net.BatteryAt(*pack))};
	CHECK(battery.TakeSnapshot().deliveredKwh == Approx(net.LastBalance().loadJ / 3.6e6).epsilon(1e-12));
}

TEST_CASE("nn solver: depleted, overloaded and fully charged strings cannot supply impossible current")
{
	Circuit net;
	SUBCASE("depleted battery still accepts charge")
	{
		auto const pack{net.AddBattery(lead(0))};
		REQUIRE(pack);
		REQUIRE(net.AddLoad(Bus::battery, 10));
		REQUIRE(net.Update(true, 0.01));
		CHECK(net.Current(*pack) == 0);
		CHECK(net.Reading(Bus::battery).voltage == 0);
		auto const converter{net.AddSource(Bus::battery, 104, 0.1)};
		REQUIRE(converter);
		REQUIRE(net.LimitSource(*converter, 20));
		REQUIRE(net.Update(true, 0.01));
		CHECK(net.Current(*pack) < 0);
		CHECK(std::get<Lead>(net.BatteryAt(*pack)).StateOfCharge() > 0);
	}
	SUBCASE("protection opens an overloaded string")
	{
		auto const pack{net.AddBattery(lead())};
		REQUIRE(pack);
		REQUIRE(net.AddLoad(Bus::battery, 0.9));
		REQUIRE(net.Update(true, 0.01));
		CHECK(net.Reading(Bus::battery).voltage == 0);
		CHECK(std::get<Lead>(net.BatteryAt(*pack)).StateOfCharge() == 0.5);
	}
	SUBCASE("full battery cannot absorb power")
	{
		auto const pack{net.AddBattery(lead(1))};
		REQUIRE(pack);
		REQUIRE(net.AddSource(Bus::battery, 104, 0.1));
		REQUIRE(net.Update(true, 0.01));
		CHECK(net.Current(*pack) == 0);
		CHECK(net.LastBalance().sourceJ == 0);
		CHECK(net.Reading(Bus::battery).voltage == Approx(104));
	}
	SUBCASE("battery runs dry after four milliseconds")
	{
		auto const pack{net.AddBattery(lead(0.004 * 10 / 3600 / 60))};
		REQUIRE(pack);
		REQUIRE(net.AddLoad(Bus::battery, 9.9));
		REQUIRE(net.Update(true, 0.01));
		CHECK(net.Current(*pack) == 0);
		CHECK(net.LastBalance().intervals == 2);
		CHECK(net.LastBalance().batteryJ == Approx(0.004 * 10 * 99));
		CHECK(std::get<Lead>(net.BatteryAt(*pack)).StateOfCharge() == 0);
	}
}

TEST_CASE("nn solver: invalid equipment and time inputs fail without mutating state")
{
	Circuit net;
	CHECK_FALSE(net.AddBattery(Lead{}));
	CHECK_FALSE(net.AddPowerLoad(Bus::control, 1, 0));
	CHECK_FALSE(net.AddCurrentLoad(Bus::battery, -1, 2));
	CHECK_FALSE(net.AddPowerLoad(Bus::battery, std::numeric_limits<double>::infinity(), 2));
	auto const pack{net.AddBattery(lead())};
	REQUIRE(pack);
	CHECK_FALSE(net.SetSource(*pack, 1, 1));
	CHECK_FALSE(net.LimitSource(*pack, 2));
	CHECK_FALSE(net.Update(true, -1));
	CHECK_FALSE(net.Update(true, std::numeric_limits<double>::quiet_NaN()));
	CHECK_FALSE(net.Update(true, 0.1, {}, 0));
	std::array const late{Circuit::SwitchEvent{0.2, *pack, false}};
	std::array const unknown{Circuit::SwitchEvent{0, *pack + 1, false}};
	std::array const unordered{Circuit::SwitchEvent{0.01, *pack, false}, Circuit::SwitchEvent{0.005, *pack, true}};
	CHECK_FALSE(net.Update(true, 0.1, late));
	CHECK_FALSE(net.Update(true, 0.1, unknown));
	CHECK_FALSE(net.Update(true, 0.1, unordered));
	REQUIRE(net.Update(true));
	CHECK(net.Reading(Bus::battery).voltage == Approx(100));
}

namespace
{
Nickel nickel()
{
	Nickel battery;
	auto &c{battery.config};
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
	c.thermal = {75000, 5, 0.003};
	REQUIRE(battery.Initialize(0.7));
	return battery;
}

struct Run
{
	double soc{};
	double temperature{};
	double volts{};
	double joules{};
	double delivered{};
};

Run runAt(int const fps)
{
	Circuit net;
	auto const pack{net.AddBattery(nickel())};
	REQUIRE(pack);
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.05));
	auto const light{net.AddPowerLoad(Bus::control, 900, 50)};
	REQUIRE(light);
	REQUIRE(net.AddCurrentLoad(Bus::control, 5, 50));
	double energy{};
	for (int tick = 0; tick < 12 * fps; ++tick)
	{
		if (tick == fps * 5)
			REQUIRE(net.SetEnabled(*light, false));
		REQUIRE(net.Update(true, 1.0 / fps));
		energy += net.LastBalance().loadJ + net.LastBalance().wireJ;
	}
	auto const &battery{std::get<Nickel>(net.BatteryAt(*pack))};
	return {battery.StateOfCharge(), battery.Condition().temperatureC, net.Reading(Bus::control).voltage,
	        energy, battery.TakeSnapshot().deliveredKwh * 3.6e6};
}
} // namespace

TEST_CASE("nn solver: NiFe charge, temperature, voltage and energy converge across frame rates")
{
	auto const reference{runAt(1000)};
	for (int const fps : {15, 30, 60, 144})
	{
		CAPTURE(fps);
		auto const result{runAt(fps)};
		CHECK(std::abs(result.soc - reference.soc) < 1e-7);
		CHECK(std::abs(result.temperature - reference.temperature) < 0.001);
		CHECK(std::abs(result.volts - reference.volts) < 0.001);
		CHECK(std::abs(result.joules - reference.joules) < 0.2);
		CHECK(std::abs(result.joules - result.delivered) < 0.2);
	}
}

TEST_CASE("nn solver: an isolated NiFe pack relaxes and self-discharges exactly once per elapsed interval")
{
	Circuit net;
	auto const pack{net.AddBattery(nickel())};
	REQUIRE(pack);
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.05));
	REQUIRE(net.AddPowerLoad(Bus::control, 1000, 60));
	REQUIRE(net.Update(true, 0.5));
	auto reference{std::get<Nickel>(net.BatteryAt(*pack))};
	auto const energy{reference.TakeSnapshot().deliveredKwh};
	REQUIRE(energy > 0);
	Nickel::Result step;
	REQUIRE(reference.Update({{}, 0, 0.01}, step));
	REQUIRE(net.Update(false, 0.01));
	auto const &rested{std::get<Nickel>(net.BatteryAt(*pack))};
	CHECK(net.Reading(Bus::control).voltage == 0);
	CHECK(rested.StateOfCharge() == reference.StateOfCharge());
	CHECK(rested.Condition().temperatureC == reference.Condition().temperatureC);
	CHECK(rested.TakeSnapshot().cell.fastVoltage == reference.TakeSnapshot().cell.fastVoltage);
	CHECK(rested.TakeSnapshot().deliveredKwh == energy);
}

TEST_CASE("nn solver: two packs share current, a blown load fuse contributes no energy")
{
	Circuit net;
	auto const first{net.AddBattery(lead())};
	auto const second{net.AddBattery(lead())};
	auto const fault{net.AddLoad(Bus::battery, 2, 12)};
	REQUIRE(first);
	REQUIRE(second);
	REQUIRE(fault);
	REQUIRE(net.AddLoad(Bus::battery, 9.95));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.FuseBlown(*fault));
	CHECK(net.Current(*fault) == 0);
	for (auto const id : {*first, *second})
	{
		CHECK(net.Current(id) == Approx(5));
		auto const &battery{std::get<Lead>(net.BatteryAt(id))};
		CHECK(battery.TakeSnapshot().deliveredKwh * 3.6e6 == Approx(99.5 * 5 * 0.01));
	}
	CHECK(net.LastBalance().loadJ == Approx(9.95));
}

TEST_CASE("nn solver: converter overload with mixed electronics can settle below both knees")
{
	Circuit net;
	auto const supply{net.AddSource(Bus::converter, 110, 0.219)};
	REQUIRE(supply);
	REQUIRE(net.LimitSource(*supply, 31));
	REQUIRE(net.Connect(Bus::converter, Bus::control, 0.0974));
	REQUIRE(net.AddCurrentLoad(Bus::control, 30, 50));
	REQUIRE(net.AddPowerLoad(Bus::control, 107, 60));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Reading(Bus::control).voltage == Approx(31 / (30.0 / 50 + 107.0 / 3600)));
	CHECK(net.Current(*supply) == Approx(31));
	CHECK(net.LastBalance().iterations <= 64);
}

TEST_CASE("nn solver: a damaged pack does not prevent independent supply or consume power")
{
	auto battery{lead()};
	battery.TripCircuit();
	Circuit net;
	auto const pack{net.AddBattery(std::move(battery))};
	REQUIRE(pack);
	REQUIRE(net.AddSource(Bus::control, 110, 0.2));
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(net.AddLoad(Bus::control, 10.8));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Current(*pack) == 0);
	CHECK(net.Reading(Bus::control).voltage == Approx(108));
}

TEST_CASE("nn solver: a load exactly at the current rating does not oscillate between source regions")
{
	for (auto const resistance : {0.011, 0.014, 0.017})
	{
		Circuit net;
		auto const converter{net.AddSource(Bus::control, 110, resistance)};
		REQUIRE(converter);
		REQUIRE(net.LimitSource(*converter, 1));
		REQUIRE(net.AddLoad(Bus::control, 110 - resistance));
		REQUIRE(net.Update(true, 0.1));
		CHECK(net.Current(*converter) == Approx(1));
		CHECK(net.LastBalance().iterations <= 2);
	}
}

TEST_CASE("nn solver: failed supply steps retain the last readings and expose their status")
{
	physics::LowVoltageSupply supply;
	REQUIRE(supply.Circuit().AddSource(Bus::control, 100, 1));
	REQUIRE(supply.Circuit().AddLoad(Bus::control, 9));
	REQUIRE(supply.UpdateCircuit(0.01));
	CHECK(supply.CircuitSettled());
	CHECK(supply.Voltage24v() == Approx(90));
	CHECK_FALSE(supply.UpdateCircuit(-1));
	CHECK_FALSE(supply.CircuitSettled());
	CHECK(supply.Voltage24v() == Approx(90));
	REQUIRE(supply.UpdateCircuit(0.01));
	CHECK(supply.CircuitSettled());
}

TEST_CASE("nn solver: a pair of simultaneously switched coils discharges the lead pack once")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	physics::Contactor::Config const config{100, 100, 2, 0.7, 0.2, 0.05, 0.03, 100};
	auto const a{net.AddContactor(Bus::control, config).value()};
	auto const b{net.AddContactor(Bus::control, config).value()};
	std::array<Circuit::SwitchEvent, 2> const switches{{{0.02, a, true}, {0.02, b, true}}};
	REQUIRE(net.Update(true, 0.3, switches));
	CHECK(net.ContactorAt(a).Closed());
	CHECK(net.ContactorAt(b).Closed());
	CHECK(net.Current(pack) == Approx(100.0 / 100.2));
	auto const &balance{net.LastBalance()};
	CHECK(balance.batteryJ == Approx(balance.loadJ + balance.wireJ));
	auto const &battery{std::get<Lead>(net.BatteryAt(pack))};
	CHECK(battery.TakeSnapshot().deliveredKwh == Approx(balance.batteryJ / 3.6e6).epsilon(1e-10));
	auto const charged{battery.StateOfCharge()};
	REQUIRE(net.Update(false, 0.1));
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK(net.Commanded(a));
	CHECK(net.Current(a) == 0);
	CHECK(battery.StateOfCharge() == charged);
}

TEST_CASE("nn solver: a current-limited rotary converter shares the load with a lead pack")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	physics::RotaryConverter::Config const config{1.2, 0.03, 18, 60, 0.95, 0.09, 102, 40, 0.25, 3};
	auto const generator{net.AddRotaryConverter(config).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.02));
	REQUIRE(net.Connect(Bus::converter, Bus::control, 0.02));
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 6));
	CHECK(std::get<Lead>(net.BatteryAt(pack)).StateOfCharge() > 0.5);
	CHECK(net.Current(pack) == Approx(-2.0 / 0.14).epsilon(0.001));
	auto const load{net.AddCurrentLoad(Bus::control, 55, 60).value()};
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(generator) == Approx(40));
	CHECK(net.Current(pack) == Approx(15));
	auto const &balance{net.LastBalance()};
	CHECK(balance.rotary.outputJ == Approx(balance.sourceJ));
	CHECK(balance.rotary.outputJ + balance.batteryJ == Approx(balance.loadJ + balance.wireJ));
	REQUIRE(net.SetEnabled(load, false));
	REQUIRE(net.SetRotarySupply(0));
	REQUIRE(net.Update(true, 2));
	CHECK(net.Current(generator) == 0);
}

namespace
{
Circuit::ChargerConfig chargerConfig()
{
	Circuit::ChargerConfig config;
	config.feederOhms = 0.1;
	config.cableOhms = 0.1;
	config.chargeAmps = 20;
	config.tripDelay = 0.015;
	config.bac = {110, 110, 2.2, 0.7, 0.2, 0.05, 0.03, 110, 0.001, "BAC"};
	return config;
}

void checkChargerBalance(Circuit const &net)
{
	auto const &b{net.LastBalance()};
	CHECK(b.sourceJ + b.batteryJ == Approx(b.loadJ + b.wireJ + b.chargerJ).epsilon(1e-8).scale(1));
	CHECK(b.maxResidual <= 1e-8);
}
} // namespace

TEST_CASE("charging circuit: BAC pickup, uninterrupted BR delay, magnetic decay and rearming")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	auto const generator{net.AddSource(Bus::converter, 103, 0.1).value()};
	REQUIRE(net.AddCharger(generator, chargerConfig()));
	auto const &state{*net.Charging()};
	auto const bac{*state.bac};
	REQUIRE(net.Update(true, 0.2));
	CHECK_FALSE(net.Commanded(bac));
	CHECK(net.Current(pack) == 0);
	REQUIRE(net.SetSource(generator, 110, 0.1));
	REQUIRE(net.Update(true, 0.04));
	CHECK(net.Commanded(bac));
	CHECK_FALSE(net.ContactorAt(bac).Closed());
	CHECK(net.Current(pack) == 0);
	REQUIRE(net.Update(true, 0.2));
	CHECK(net.ContactorAt(bac).Closed());
	CHECK(net.Current(pack) == Approx(-20));
	checkChargerBalance(net);

	REQUIRE(net.SetSource(generator, 94, 0.1));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Current(generator) < -12);
	CHECK(state.reverseSeconds == Approx(0.01));
	REQUIRE(net.SetSource(generator, 99, 0.1));
	REQUIRE(net.Update(true, 0.02));
	CHECK(net.Current(generator) < 0);
	CHECK(state.reverseSeconds == 0);
	CHECK(net.Commanded(bac));
	REQUIRE(net.SetSource(generator, 94, 0.1));
	REQUIRE(net.Update(true, 0.014));
	CHECK_FALSE(state.tripped);
	REQUIRE(net.Update(true, 0.001));
	CHECK(state.tripped);
	CHECK_FALSE(net.Commanded(bac));
	CHECK(net.ContactorAt(bac).Closed());
	CHECK(net.Current(pack) > 12);
	REQUIRE(net.Update(true, 0.1));
	CHECK_FALSE(net.ContactorAt(bac).Closed());
	CHECK(net.Current(generator) == 0);
	CHECK(net.Current(pack) == 0);
	REQUIRE(net.SetSource(generator, 110, 0.1));
	REQUIRE(net.Update(true, 0.2));
	CHECK(net.Current(pack) < 0);
}

TEST_CASE("charging circuit: BR observes the generator and a failed BR leaves the backfeed path intact")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	auto const generator{net.AddSource(Bus::converter, 110, 0.1).value()};
	REQUIRE(net.AddCharger(generator, chargerConfig()));
	REQUIRE(net.Update(true, 0.2));
	auto const load{net.AddCurrentLoad(Bus::control, 55, 60).value()};
	REQUIRE(net.SetSource(generator, 100, 0.1));
	REQUIRE(net.Update(true, 0.3));
	CHECK(net.Current(pack) > 12);
	CHECK(net.Current(generator) > 0);
	CHECK(net.ContactorAt(*net.Charging()->bac).Closed());
	REQUIRE(net.SetEnabled(load, false));
	REQUIRE(net.SetReverseRelayFailed(true));
	REQUIRE(net.SetSource(generator, 90, 0.1));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(generator) < -12);
	CHECK(net.Current(pack) > 12);
	CHECK_FALSE(net.Charging()->tripped);
	checkChargerBalance(net);
	REQUIRE(net.SetReverseRelayFailed(false));
	REQUIRE(net.Update(true, 0.2));
	CHECK(net.Current(generator) == 0);
}

TEST_CASE("charging circuit: diode voltage drop, zero crossing and no reverse supply")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	auto const generator{net.AddSource(Bus::converter, 105, 0.1).value()};
	auto config{chargerConfig()};
	config.isolation = Circuit::Isolation::diode;
	config.diodeDrop = 0.8;
	config.chargeAmps = 0;
	REQUIRE(net.AddCharger(generator, config));
	CHECK(net.CoilCount() == 0);
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(pack) == Approx(-10.5));
	CHECK(net.LastBalance().chargerJ == Approx(8.4));
	checkChargerBalance(net);
	for (double const volts : {100.8, 99.0, 0.0})
	{
		REQUIRE(net.SetSource(generator, volts, 0.1));
		REQUIRE(net.Update(true, 0.1));
		CHECK(net.Current(generator) == 0);
		CHECK(net.Current(pack) == 0);
	}
	REQUIRE(net.Update(false, 0.1));
	CHECK(net.Reading(Bus::control).voltage == 0);
}

TEST_CASE("charging circuit: electronic charge ceiling is independent of converter and load current")
{
	Circuit net;
	auto const pack{net.AddBattery(lead(0.01)).value()};
	auto const generator{net.AddSource(Bus::converter, 115, 0.05).value()};
	REQUIRE(net.LimitSource(generator, 80));
	auto config{chargerConfig()};
	config.isolation = Circuit::Isolation::electronic;
	REQUIRE(net.AddCharger(generator, config));
	REQUIRE(net.AddCurrentLoad(Bus::control, 30, 50));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(generator) == Approx(50));
	CHECK(net.Current(pack) == Approx(-20));
	CHECK(std::get<Lead>(net.BatteryAt(pack)).StateOfCharge() > 0.01);
	CHECK(net.LastBalance().chargerJ > 0);
	checkChargerBalance(net);
	REQUIRE(net.LimitSource(generator, 35));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Current(generator) == Approx(35));
	CHECK(net.Current(pack) == Approx(-5));
	REQUIRE(net.SetSource(generator, 0, 0.05));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Current(pack) == Approx(30));
	CHECK(net.Current(generator) == 0);
	checkChargerBalance(net);
}

TEST_CASE("charging circuit: reversible rotary generator starts, coasts through zero, trips and restarts")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	auto const generator{net.AddRotaryConverter({1.2, 0.03, 18, 60, 0.95, 0.09, 110, 80, 0.25, 3, true}).value()};
	REQUIRE(net.AddCharger(generator, chargerConfig()));
	auto const &state{*net.Charging()};
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Current(pack) == 0);
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 4));
	CHECK(net.ContactorAt(*state.bac).Closed());
	CHECK(net.Current(pack) < 0);
	checkChargerBalance(net);
	REQUIRE(net.SetRotarySupply(0));
	bool reversed{};
	bool released{};
	for (int step = 0; step < 300; ++step)
	{
		REQUIRE(net.Update(true, 0.005));
		if (net.Current(generator) < -12 && net.Current(pack) > 0)
			reversed = true;
		if (reversed && !net.ContactorAt(*state.bac).Closed())
		{
			released = true;
			break;
		}
	}
	CHECK(reversed);
	CHECK(released);
	CHECK_FALSE(net.FuseBlown(state.cable));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Current(pack) == 0);
	CHECK(net.Rotary()->Speed() > 0);
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 4));
	CHECK(net.Current(pack) < 0);
}

TEST_CASE("charging circuit: external supply, main disconnect and a single 60 A series fuse rating")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	auto const generator{net.AddSource(Bus::converter, 0, 0.1).value()};
	auto const plug{net.AddExternalCharger(110, 0.1, 15).value()};
	REQUIRE(net.AddCharger(generator, chargerConfig()));
	auto const cable{net.Charging()->cable};
	CHECK_FALSE(net.Commanded(plug));
	REQUIRE(net.SetEnabled(plug, true));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(plug) == Approx(15));
	CHECK(net.Current(pack) == Approx(-15));
	CHECK(net.Current(generator) == 0);
	REQUIRE(net.Update(false, 0.1));
	CHECK(net.Current(pack) == 0);
	CHECK(net.Current(plug) == 0);
	REQUIRE(net.SetEnabled(plug, false));
	auto const load{net.AddCurrentLoad(Bus::control, 61, 50).value()};
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.FuseBlown(cable));
	CHECK(net.Current(pack) == 0);
	CHECK(net.Current(load) == 0);
	REQUIRE(net.SetEnabled(load, false));
	REQUIRE(net.ReplaceFuse(cable));
	REQUIRE(net.SetEnabled(plug, true));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Current(pack) == Approx(-15));
}

TEST_CASE("charging circuit: exclusive source selection, protected BAC command and atomic rollback")
{
	Circuit net;
	auto const one{net.AddSource(Bus::converter, 0, 0.2).value()};
	auto const two{net.AddSource(Bus::converter, 110, 0.1).value()};
	auto const pack{net.AddBattery(lead()).value()};
	auto config{chargerConfig()};
	CHECK_FALSE(net.AddCharger(pack, config));
	config.tripDelay = -1;
	CHECK_FALSE(net.AddCharger(one, config));
	config = chargerConfig();
	config.isolation = Circuit::Isolation::electronic;
	config.chargeAmps = 0;
	CHECK_FALSE(net.AddCharger(one, config));
	config.isolation = Circuit::Isolation::diode;
	CHECK_FALSE(net.AddCharger(one, config));
	CHECK_FALSE(net.AddExternalCharger(110, 0.1, 0));
	CHECK(net.CoilCount() == 0);
	REQUIRE(net.AddCharger(one, chargerConfig()));
	CHECK_FALSE(net.AddCharger(two, chargerConfig()));
	auto const &state{*net.Charging()};
	CHECK_FALSE(net.SetEnabled(*state.bac, true));
	CHECK_FALSE(net.SetEnabled(state.feeder, true));
	CHECK_FALSE(net.SetProgram({{{{}, {}}, {{1, 0}, {*state.bac}}}, {}}));
	CHECK_FALSE(net.Commanded(two));
	CHECK_FALSE(net.SetEnabled(two, true));
	CHECK_FALSE(net.SelectConverter(pack));
	CHECK_FALSE(net.LimitSource(one, 10));
	REQUIRE(net.SelectConverter(two));
	CHECK_FALSE(net.Commanded(one));
	CHECK(net.Commanded(two));
	auto const third{net.AddSource(Bus::converter, 112, 0.1).value()};
	CHECK_FALSE(net.Commanded(third));
	REQUIRE(net.Update(true, 0.3));
	CHECK(net.Current(two) > 0);
	REQUIRE(net.SetSource(two, 94, 0.1));
	REQUIRE(net.Update(true, 0.01));
	auto const saved{state.reverseSeconds};
	std::array<Circuit::SwitchEvent, 1> const invalid{{{0.1, *state.bac, true}}};
	CHECK_FALSE(net.Update(true, 0.2, invalid));
	CHECK(state.reverseSeconds == saved);
	CHECK(net.Commanded(*state.bac));
	CHECK(net.ContactorAt(*state.bac).Closed());
}

TEST_CASE("charging circuit: interrupted pickup and changing machines require an open BAC")
{
	Circuit net;
	REQUIRE(net.AddBattery(lead()));
	auto const one{net.AddSource(Bus::converter, 110, 0.1).value()};
	auto const two{net.AddSource(Bus::converter, 0, 0.1).value()};
	REQUIRE(net.AddCharger(one, chargerConfig()));
	auto const bac{*net.Charging()->bac};
	REQUIRE(net.Update(true, 0.04));
	REQUIRE(net.SetSource(one, 100, 0.1));
	REQUIRE(net.Update(true, 0.2));
	CHECK_FALSE(net.Commanded(bac));
	CHECK_FALSE(net.ContactorAt(bac).Closed());
	REQUIRE(net.SetSource(one, 110, 0.1));
	REQUIRE(net.Update(true, 0.2));
	CHECK_FALSE(net.SelectConverter(two));
	REQUIRE(net.SetEnabled(one, false));
	REQUIRE(net.Update(true, 0.2));
	REQUIRE(net.SelectConverter(two));
	REQUIRE(net.Update(true, 0.1));
	CHECK_FALSE(net.ContactorAt(bac).Closed());
	CHECK(net.Current(two) == 0);
}

namespace
{
// Synthetic 100 V bench. The displacement includes the drive ratio.
Circuit::CompressorConfig pumpConfig()
{
	return {{100, 100, 2, 0.7, 0.2, 0.05, 0.03, 0, 0.001, "Pump"},
	        1.8, 0.4, 0.05, 1, 0.00004, 0.6, 0.1, 60};
}
} // namespace

TEST_CASE("auxiliary compressor: pickup, inrush, speed, air delivery and rundown on the battery bus")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.01));
	REQUIRE(net.AddAuxiliaryCompressor(pumpConfig()));
	auto const &pump{*net.Compressor()};
	REQUIRE(net.SetCompressorSupply(true, 0, 6));
	REQUIRE(net.Update(true, 0.04));
	CHECK(net.Current(pump.contactor) > 0);
	CHECK(net.Current(pump.motor) == 0);
	CHECK(pump.pressure == 0);
	REQUIRE(net.Update(true, 0.04));
	auto const inrush{net.Current(pump.motor)};
	auto const dip{net.Reading(Bus::control).voltage};
	CHECK(inrush > 50);
	CHECK(dip < 95);
	CHECK(net.Current(pack) == Approx(inrush + net.Current(pump.contactor)));
	CHECK(pump.speed > 0);
	REQUIRE(net.Update(true, 3));
	CHECK(net.Current(pump.motor) < inrush);
	CHECK(net.Reading(Bus::control).voltage > dip);
	CHECK(pump.speed > 150);
	CHECK(pump.flow > 0);
	CHECK(pump.pressure > 0.1);
	CHECK(std::get<Lead>(net.BatteryAt(pack)).StateOfCharge() < 0.5);
	checkChargerBalance(net);
	auto const before{pump.pressure};
	REQUIRE(net.Update(false, 0.1));
	CHECK(net.Current(pack) == 0);
	CHECK(net.Current(pump.motor) == 0);
	CHECK(net.Reading(Bus::control).voltage == 0);
	CHECK(pump.speed > 0);
	CHECK(pump.pressure > before);
	REQUIRE(net.Update(false, 10));
	CHECK(pump.speed == 0);
	CHECK(pump.flow == 0);
}

TEST_CASE("auxiliary compressor: resistance SOH changes the filling time and the governor stops the drive")
{
	auto const fill = [](double resistance) {
		Circuit net;
		auto battery{lead()};
		physics::BatteryStart start;
		start.soc = {0.5, 0.5};
		start.resistanceSOH = {resistance, resistance};
		REQUIRE(battery.Initialize(start));
		REQUIRE(net.AddBattery(battery));
		REQUIRE(net.Connect(Bus::battery, Bus::control, 0.01));
		REQUIRE(net.AddAuxiliaryCompressor(pumpConfig()));
		REQUIRE(net.SetCompressorSupply(true, 0, 6));
		auto const &pump{*net.Compressor()};
		REQUIRE(net.Update(true, 3));
		auto const light{net.Current(pump.motor)};
		REQUIRE(net.Update(true, 50));
		CHECK(net.Current(pump.motor) > light);
		int seconds{53};
		while (!pump.cutOut && seconds < 180)
		{
			REQUIRE(net.Update(true, 1));
			++seconds;
		}
		REQUIRE(pump.cutOut);
		CHECK_FALSE(net.Commanded(pump.contactor));
		REQUIRE(net.Update(true, 2));
		CHECK(pump.speed == 0);
		CHECK(net.Current(pump.motor) == 0);
		CHECK(pump.pressure > 4.7);
		REQUIRE(net.SetCompressorSupply(true, 4.4, 6));
		REQUIRE(net.Update(true, 0.2));
		CHECK_FALSE(net.Commanded(pump.contactor));
		REQUIRE(net.SetCompressorSupply(true, 4.1, 6));
		REQUIRE(net.Update(true, 0.2));
		CHECK(net.Current(pump.motor) > 0);
		return seconds;
	};
	auto const healthy{fill(1)};
	auto const worn{fill(2)};
	CHECK(worn > healthy);
}

TEST_CASE("auxiliary compressor: stall draws current but cannot pump and low pressure permits restart")
{
	Circuit net;
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	REQUIRE(net.AddAuxiliaryCompressor(pumpConfig()));
	auto const &pump{*net.Compressor()};
	REQUIRE(net.SetCompressorSupply(true, 4.2, 6));
	REQUIRE(net.Update(true, 2));
	CHECK(net.Current(pump.motor) == Approx(30).epsilon(0.05));
	REQUIRE(net.SetSource(source, 40, 0.1));
	REQUIRE(net.Update(true, 2));
	CHECK(net.ContactorAt(pump.contactor).Closed());
	CHECK(pump.speed == 0);
	CHECK(net.Current(pump.motor) > 20);
	CHECK(pump.flow == 0);
	auto const stalled{pump.pressure};
	REQUIRE(net.Update(true, 1));
	CHECK(pump.pressure < stalled);
	REQUIRE(net.SetCompressorSupply(true, 0, 6));
	REQUIRE(net.Update(true, 1));
	CHECK(pump.speed > 0);
	CHECK(pump.pressure > 0);
}

TEST_CASE("auxiliary compressor: a weak bus releases and re-picks the contactor under a sustained command")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 100, 2.5));
	auto config{pumpConfig()};
	config.contactor.dropoutCurrent = 0.55;
	REQUIRE(net.AddAuxiliaryCompressor(config));
	REQUIRE(net.SetCompressorSupply(true, 4, 6));
	auto const &pump{*net.Compressor()};
	int pickups{};
	bool last{};
	for (int step = 0; step < 100; ++step)
	{
		REQUIRE(net.Update(true, 0.005));
		auto const closed{net.ContactorAt(pump.contactor).Closed()};
		if (!last && closed)
			++pickups;
		last = closed;
	}
	CHECK(pickups >= 2);
	CHECK(pump.speed == 0);
	REQUIRE(net.SetCompressorSupply(false, pump.pressure, 6));
	REQUIRE(net.Update(true, 0.2));
	CHECK_FALSE(net.ContactorAt(pump.contactor).Closed());
	CHECK(net.Current(pump.motor) == 0);
}

TEST_CASE("auxiliary compressor: protection, invalid settings and rejected updates preserve the network")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 100, 0.1));
	auto config{pumpConfig()};
	config.inertia = 0;
	CHECK_FALSE(net.AddAuxiliaryCompressor(config));
	config = pumpConfig();
	config.efficiency = 1.1;
	CHECK_FALSE(net.AddAuxiliaryCompressor(config));
	config = pumpConfig();
	config.cutIn = config.cutOut;
	CHECK_FALSE(net.AddAuxiliaryCompressor(config));
	CHECK(net.CoilCount() == 0);
	config = pumpConfig();
	config.fuseAmps = 45;
	REQUIRE(net.AddAuxiliaryCompressor(config));
	CHECK_FALSE(net.AddAuxiliaryCompressor(config));
	auto const &pump{*net.Compressor()};
	CHECK_FALSE(net.SetCompressorSupply(true, -1, 6));
	REQUIRE(net.SetCompressorSupply(true, 0, 6));
	CHECK_FALSE(net.SetEnabled(pump.contactor, true));
	std::array<Circuit::SwitchEvent, 1> const invalid{{{0.3, pump.motor, true}}};
	CHECK_FALSE(net.Update(true, 0.4, invalid));
	CHECK_FALSE(net.FuseBlown(pump.motor));
	CHECK(pump.pressure == 0);
	REQUIRE(net.Update(true, 0.4));
	CHECK(net.FuseBlown(pump.motor));
	CHECK(net.Current(pump.motor) == 0);
	CHECK(pump.speed == 0);
	CHECK(pump.pressure == 0);
}

TEST_CASE("auxiliary compressor: pantograph valve commands draw real winding current and release on a dead bus")
{
	Circuit net;
	using Valve = Circuit::PantographValve;
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const coil{net.AddPantographValve(Valve::front, pumpConfig().contactor).value()};
	CHECK_FALSE(net.AddPantographValve(Valve::front, pumpConfig().contactor));
	CHECK_FALSE(net.SetEnabled(coil, true));
	CHECK_FALSE(net.SetProgram({{{{}, {}}, {{1, 0}, {coil}}}, {}}));
	CHECK_FALSE(net.OperateValve(Valve::front, true));
	CHECK(net.OperateValve(Valve::rear, true));
	REQUIRE(net.Update(true, 0.2));
	CHECK(net.OperateValve(Valve::front, true));
	CHECK(net.Current(source) == Approx(net.Current(coil)));
	REQUIRE(net.SetEnabled(source, false));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.OperateValve(Valve::front, false));
	REQUIRE(net.Update(true, 0.1));
	CHECK_FALSE(net.OperateValve(Valve::front, false));
}

TEST_CASE("LV equipment: a cold bulb heats, follows the voltage law and cools after disconnection")
{
	Circuit net;
	auto const source{net.AddSource(Bus::control, 110, 0.1).value()};
	auto const lamp{net.AddBulb(Bus::control, {110, 110, 0.1, 0.08}).value()};
	REQUIRE(net.Update(true));
	CHECK(net.Current(lamp) == Approx(110.0 / 11.1));
	CHECK(net.Output(lamp) == 0);
	REQUIRE(net.Update(true, 0.08));
	CHECK(net.Output(lamp) > 0);
	CHECK(net.Output(lamp) < 0.1);
	REQUIRE(net.Update(true, 2));
	CHECK(net.Current(lamp) == Approx(1).epsilon(0.001));
	CHECK(net.Output(lamp) == Approx(std::pow(net.Reading(Bus::control).voltage / 110, 3.4)));
	checkChargerBalance(net);
	REQUIRE(net.SetSource(source, 85, 0.1));
	REQUIRE(net.Update(true, 2));
	auto const dim{net.Output(lamp)};
	CHECK(dim == Approx(std::pow(net.Reading(Bus::control).voltage / 110, 3.4)));
	CHECK(dim < 0.5);
	REQUIRE(net.SetEnabled(lamp, false));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Current(lamp) == 0);
	CHECK(net.Output(lamp) > 0);
	CHECK(net.Output(lamp) < dim);
	REQUIRE(net.Update(true, 2));
	CHECK(net.Output(lamp) < 1e-10);
}

TEST_CASE("LV equipment: the auxiliary compressor dims a warm bulb while a regulated LED maintains output")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.01));
	auto const lamp{net.AddBulb(Bus::control, {100, 100, 0.1, 0.04}).value()};
	auto const led{net.AddPowerLoad(Bus::control, 40, 75).value()};
	REQUIRE(net.AddAuxiliaryCompressor(pumpConfig()));
	REQUIRE(net.SetCompressorSupply(false, 0, 6));
	REQUIRE(net.Update(true, 2));
	auto const before{net.Output(lamp)};
	auto const ledIdle{net.Current(led)};
	REQUIRE(net.SetCompressorSupply(true, 0, 6));
	REQUIRE(net.Update(true, 0.2));
	auto const dip{net.Output(lamp)};
	CHECK(dip < before * 0.9);
	CHECK(net.Output(led) == Approx(1));
	CHECK(net.Current(led) > ledIdle);
	auto const &pump{*net.Compressor()};
	CHECK(net.Current(pack) == Approx(net.Current(lamp) + net.Current(led) + net.Current(pump.motor) + net.Current(pump.contactor)));
	checkChargerBalance(net);
	REQUIRE(net.Update(true, 3));
	CHECK(net.Output(lamp) > dip);
	REQUIRE(net.Update(false, 1));
	CHECK(net.Output(led) == 0);
	CHECK(net.Output(lamp) < 1e-10);
	CHECK(net.Current(pack) == 0);
}

TEST_CASE("LV equipment: regulated lamps fold back below the knee and window heat follows voltage squared")
{
	Circuit net;
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const led{net.AddPowerLoad(Bus::control, 80, 80).value()};
	auto const heater{net.AddLoad(Bus::control, 50).value()};
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Output(led) == Approx(1));
	REQUIRE(net.SetSource(source, 40, 0.1));
	REQUIRE(net.Update(true, 0.1));
	auto const volts{net.Reading(Bus::control).voltage};
	CHECK(net.Output(led) == Approx(volts * volts / 6400));
	CHECK(net.Current(heater) * volts == Approx(volts * volts / 50));
	checkChargerBalance(net);
}

TEST_CASE("LV equipment: two drives start together, slow down under sag and cannot backfeed a dead bus")
{
	Circuit net;
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const secondDrive{net.AddMotor(Bus::control, {100, 10, 0.5, 0.002, 0.25}).value()};
	auto const wiper{net.AddMotor(Bus::control, {100, 5, 0.5, 0.004, 0.5}).value()};
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Current(source) > 25);
	REQUIRE(net.Update(true, 2));
	CHECK(net.Output(secondDrive) == Approx(1).epsilon(0.002));
	CHECK(net.Output(wiper) == Approx(1).epsilon(0.002));
	CHECK(net.Current(source) == Approx(1.5));
	REQUIRE(net.SetSource(source, 50, 0.1));
	REQUIRE(net.Update(true, 2));
	CHECK(net.Output(secondDrive) < 0.5);
	CHECK(net.Output(wiper) > 0.45);
	REQUIRE(net.SetEnabled(source, false));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Current(secondDrive) == 0);
	CHECK(net.Current(wiper) == 0);
	CHECK(net.Output(wiper) > 0);
	CHECK(net.Reading(Bus::control).voltage == 0);
	REQUIRE(net.Update(true, 1));
	CHECK(net.Output(secondDrive) == 0);
	CHECK(net.Output(wiper) == 0);
}

TEST_CASE("LV equipment: invalid profiles, cold fuse trips and failed steps do not leave partial changes")
{
	Circuit net;
	CHECK_FALSE(net.AddBulb(Bus::control, {100, 10, 0, 0.05}));
	CHECK_FALSE(net.AddBulb(Bus::control, {100, 10, 0.1, -0.05}));
	CHECK_FALSE(net.AddMotor(Bus::control, {100, 100, 0.5, 0.002, 1}));
	CHECK_FALSE(net.AddMotor(Bus::control, {100, 10, 0.5, 0, 1}));
	CHECK(net.Empty());
	REQUIRE(net.AddSource(Bus::control, 100, 0.1));
	auto const lamp{net.AddBulb(Bus::control, {100, 100, 0.1, 0.08}, 5).value()};
	auto const second{net.AddBulb(Bus::control, {100, 100, 0.1, 0.08}).value()};
	auto const drive{net.AddMotor(Bus::control, {100, 10, 0.5, 0.002, 0.25}).value()};
	std::array<Circuit::SwitchEvent, 1> const invalid{{{0.4, 999, false}}};
	CHECK_FALSE(net.Update(true, 1, invalid));
	CHECK_FALSE(net.FuseBlown(lamp));
	CHECK(net.Output(second) == 0);
	CHECK(net.Output(drive) == 0);
	REQUIRE(net.Update(true, 1));
	CHECK(net.FuseBlown(lamp));
	CHECK(net.Output(lamp) == 0);
	CHECK(net.Output(second) > 0.9);
	CHECK(net.Output(drive) > 0.9);
}

TEST_CASE("LV meters: signed battery shunt, terminal voltage and control bus follow the accepted step")
{
	physics::LowVoltageSupply supply;
	auto &net{supply.Circuit()};
	auto const &meters{supply.Meters()};
	CHECK_FALSE(meters.valid);
	supply.SetBatteryOnForTest(true);
	auto const pack{net.AddBattery(lead()).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(net.AddCurrentLoad(Bus::control, 10, 50));
	auto const generator{net.AddSource(Bus::converter, 110, 0.1).value()};
	REQUIRE(net.Connect(Bus::converter, Bus::control, 0.1));
	REQUIRE(net.SetEnabled(generator, false));
	REQUIRE(supply.UpdateCircuit(0.1));
	CHECK(meters.valid);
	CHECK(meters.connected);
	CHECK_FALSE(meters.charging);
	CHECK(meters.batteryVoltage == Approx(99));
	CHECK(meters.controlVoltage == Approx(98));
	CHECK(meters.batteryCurrent == Approx(10));
	CHECK(meters.loadCurrent == Approx(10));
	CHECK(meters.capacityAh == Approx(30 - 1.0 / 3600));
	CHECK(meters.soc == Approx(100 * meters.capacityAh / 60));
	CHECK(meters.soh == Approx(100));
	CHECK(meters.temperatureC == Approx(20));
	REQUIRE(net.SetEnabled(generator, true));
	REQUIRE(supply.UpdateCircuit(0.1));
	CHECK(meters.charging);
	CHECK(meters.batteryCurrent == Approx(-20));
	CHECK(meters.batteryCurrent == net.Current(pack));
	CHECK(meters.converterCurrent == Approx(30));
	CHECK(meters.converterVoltage == Approx(107));
	CHECK(meters.loadCurrent == Approx(10));
	CHECK_FALSE(supply.UpdateCircuit(-1));
	CHECK_FALSE(meters.valid);
	CHECK(meters.fault);
	CHECK(meters.batteryCurrent == Approx(-20));
	supply.DisconnectBattery();
	REQUIRE(supply.UpdateCircuit(0.1));
	CHECK_FALSE(meters.fault);
	CHECK_FALSE(meters.connected);
	CHECK_FALSE(meters.charging);
	CHECK(meters.batteryCurrent == 0);
	CHECK(meters.batteryVoltage == Approx(100));
	CHECK(meters.controlVoltage == Approx(108));
}

TEST_CASE("LV meters: external charging, branch fuses and terminal loads are not confused with cable current")
{
	Circuit net;
	auto const pack{net.AddBattery(lead()).value()};
	auto const charger{net.AddExternalCharger(115, 0.1, 10).value()};
	REQUIRE(net.SetEnabled(charger, true));
	REQUIRE(net.AddCurrentLoad(Bus::battery, 3, 60));
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(net.Update(true, 0.05));
	auto const charging{net.ReadMeters(true)};
	CHECK(charging.charging);
	CHECK(charging.batteryCurrent == Approx(-7));
	CHECK(charging.loadCurrent == Approx(3));
	CHECK(charging.converterCurrent == 0);
	REQUIRE(net.AddLoad(Bus::control, 20, 1));
	REQUIRE(net.Update(true, 0.05));
	auto const fault{net.ReadMeters(true)};
	CHECK(fault.fault);
	CHECK(fault.fuseBlown);
	CHECK(fault.protection == 0);
	CHECK(fault.batteryCurrent == net.Current(pack));
}

TEST_CASE("LV meters: NiFe capacity, temperature and health remain visible after a pack fuse trips")
{
	auto battery{nickel()};
	auto start{physics::BatteryStart::Fixed(0.7, 12)};
	start.capacitySOH = {0.8, 0.8};
	REQUIRE(battery.Initialize(start));
	Circuit net;
	REQUIRE(net.AddBattery(battery, 1));
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(net.AddLoad(Bus::control, 20));
	REQUIRE(net.Update(true, 0.01));
	auto const meters{net.ReadMeters(true)};
	CHECK(meters.soc == Approx(70));
	CHECK(meters.soh == Approx(80));
	CHECK(meters.capacityAh == Approx(33.6));
	CHECK(meters.temperatureC == Approx(12));
	CHECK(meters.protection == 2);
	CHECK_FALSE(meters.connected);
	CHECK(meters.batteryCurrent == 0);
}

TEST_CASE("LV meters: BR trip precedes physical BAC dropout and reverses the charging indication")
{
	Circuit net;
	REQUIRE(net.AddBattery(lead()));
	auto const generator{net.AddSource(Bus::converter, 110, 0.1).value()};
	REQUIRE(net.AddCharger(generator, chargerConfig()));
	REQUIRE(net.Update(true, 0.2));
	CHECK(net.ReadMeters(true).charging);
	REQUIRE(net.SetSource(generator, 94, 0.1));
	REQUIRE(net.Update(true, 0.015));
	auto const tripped{net.ReadMeters(true)};
	CHECK(tripped.relayTripped);
	CHECK(tripped.contactorClosed);
	CHECK(tripped.fault);
	CHECK_FALSE(tripped.charging);
	CHECK(tripped.converterCurrent < -12);
	REQUIRE(net.Update(true, 0.1));
	CHECK_FALSE(net.ReadMeters(true).contactorClosed);
	REQUIRE(net.SetReverseRelayFailed(true));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.ReadMeters(true).relayFailed);
	CHECK(net.ReadMeters(true).fault);
}

TEST_CASE("LV meters: CSV keeps the sign and leaves uncalibrated field current empty")
{
	physics::LowVoltageMeters meters;
	meters.batteryCurrent = -2.5;
	meters.charging = true;
	meters.valid = true;
	CHECK(meters.CsvLine(1.25) == "1.25,0,-2.5,0,0,0,0,0,0,0,,0,0,0,0,0,1,0,0,0,0,0,1,0\n");
	meters.fieldCalibrated = true;
	meters.fieldCurrent = 2;
	CHECK(meters.CsvLine(0) == "0,0,-2.5,0,0,0,0,0,0,0,2,0,0,0,0,0,1,0,0,0,0,0,1,0\n");
	auto const header{physics::LowVoltageMeters::csvHeader};
	CHECK(std::ranges::count(header, ',') == 23);
	std::map<std::string, double> values;
	physics::LowVoltageMeters::Channels([&values, &meters](char const *name, auto field) {
		CHECK(values.emplace(name, meters.*field).second);
	});
	CHECK(values.at("aux_battery_current") == -2.5);
	CHECK(values.at("aux_battery_charging") == 1);
	CHECK(values.at("converter_field_current") == 2);
}

TEST_CASE("LV fuse: cold time-current curve, selective opening and interval energy are independent of frame time")
{
	for (auto const dt : {1.0, 0.01, 0.001})
	{
		Circuit net;
		auto const supply{net.AddSource(Bus::control, 100, 0.1, 10).value()};
		auto const load{net.AddLoad(Bus::control, 4.9, 10).value()};
		REQUIRE(net.SetFuseI2t(supply, 200));
		REQUIRE(net.SetFuseI2t(load, 100));
		auto const melt{std::log(4.0 / 3.0)};
		double joules{};
		for (int i = 0; i < std::lround(1 / dt); ++i)
		{
			REQUIRE(net.Update(true, dt));
			joules += net.LastBalance().loadJ;
		}
		CHECK(net.FuseBlown(load));
		CHECK(net.Current(load) == 0);
		CHECK(net.FuseHeat(load) == 1);
		CHECK_FALSE(net.FuseBlown(supply));
		CHECK(net.FuseHeat(supply) == Approx(4 * (1 - std::exp(-melt / 2)) * std::exp(-(1 - melt) / 2)));
		CHECK(joules == Approx(98 * 20 * melt));
	}
}

TEST_CASE("LV fuse: repeated pulses, cooling, reverse flow, replacement and rollback")
{
	Circuit net;
	auto const supply{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const link{net.Connect(Bus::battery, Bus::control, 0.1, 10).value()};
	auto const load{net.AddLoad(Bus::battery, 4.8).value()};
	CHECK_FALSE(net.SetFuseI2t(supply, 100));
	CHECK_FALSE(net.SetFuseI2t(link, -1));
	CHECK_FALSE(net.SetFuseI2t(link, std::numeric_limits<double>::infinity()));
	CHECK_FALSE(net.BlowFuse(load));
	REQUIRE(net.SetFuseI2t(link, 100));
	REQUIRE(net.Update(true, 0.15));
	CHECK(net.Current(link) == Approx(-20));
	auto const warm{net.FuseHeat(link)};
	CHECK(warm == Approx(4 * (1 - std::exp(-0.15))));
	CHECK_FALSE(net.SetFuseI2t(link, 200));
	std::array invalid{Circuit::SwitchEvent{0.5, 999, false}};
	CHECK_FALSE(net.Update(true, 1, invalid));
	CHECK(net.FuseHeat(link) == warm);
	CHECK_FALSE(net.FuseBlown(link));
	REQUIRE(net.Update(false, 0.01));
	CHECK(net.FuseHeat(link) == Approx(warm * std::exp(-0.01)));
	REQUIRE(net.Update(true, 0.15));
	CHECK(net.FuseBlown(link));
	REQUIRE(net.ReplaceFuse(link));
	CHECK(net.FuseHeat(link) == 0);
	REQUIRE(net.Update(true, std::log(4.0 / 3.0)));
	CHECK(net.FuseBlown(link));
	CHECK(net.Current(link) == 0);
	CHECK(net.Reading(Bus::battery).voltage == 0);
	REQUIRE(net.ReplaceFuse(link));
	REQUIRE(net.BlowFuse(link));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Current(link) == 0);
}

TEST_CASE("LV faults: a shorted lead cell removes one cell from a series string without resetting charge")
{
	Circuit net;
	auto battery{lead()};
	battery.config.sectionCount = 2;
	battery.config.cellsPerSection = 25;
	REQUIRE(battery.Initialize(0.5));
	auto const id{net.AddBattery(battery).value()};
	auto const cable{net.Connect(Bus::battery, Bus::control, 0.1).value()};
	REQUIRE(net.AddCurrentLoad(Bus::control, 10, 50));
	REQUIRE(net.SetCellShorted(id, true));
	REQUIRE(net.SetFaults(cable, {.extraOhms = 0.2}));
	REQUIRE(net.Update(true, 0.1));
	auto const &model{std::get<Lead>(net.BatteryAt(id))};
	CHECK(model.TerminalVoltage() == Approx(98 - 10 * 0.098));
	CHECK(model.LastPoint().sections[0].terminalVoltage == Approx(24 * 1.98));
	CHECK(model.LastPoint().sections[1].terminalVoltage == Approx(25 * 1.98));
	CHECK(net.ReadMeters(true).batteryVoltage == Approx(model.TerminalVoltage()));
	CHECK(net.ReadMeters(true).controlVoltage == Approx(model.TerminalVoltage() - 3));
	CHECK(net.LastBalance().wireJ == Approx(3));
	CHECK(net.LastBalance().batteryJ == Approx(model.TakeSnapshot().deliveredKwh * 3.6e6));
	CHECK(net.ReadMeters(true).fault);
	auto const soc{model.StateOfCharge()};
	REQUIRE(net.SetFaults(id, {.open = true}));
	REQUIRE(net.Update(true, 1));
	CHECK_FALSE(net.ReadMeters(true).connected);
	CHECK(net.Current(id) == 0);
	CHECK(net.Reading(Bus::control).voltage == 0);
	CHECK(model.StateOfCharge() == soc);
	REQUIRE(net.SetCellShorted(id, false));
	REQUIRE(net.SetFaults(cable, {}));
	REQUIRE(net.SetFaults(id, {}));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.ReadMeters(true).controlVoltage == Approx(98));
	CHECK_FALSE(net.ReadMeters(true).fault);
	CHECK(model.StateOfCharge() < soc);
}

TEST_CASE("LV faults: a shorted NiFe cell reduces OCV and a broken string cannot charge")
{
	Circuit net;
	auto const id{net.AddBattery(nickel()).value()};
	REQUIRE(net.Update(true));
	auto const volts{net.Reading(Bus::battery).voltage};
	REQUIRE(net.SetCellShorted(id, true));
	REQUIRE(net.Update(true));
	CHECK(net.Reading(Bus::battery).voltage == Approx(volts * 71 / 72));
	REQUIRE(net.SetFaults(id, {.open = true}));
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(net.AddSource(Bus::control, 105, 0.2));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Current(id) == 0);
	CHECK_FALSE(net.ReadMeters(true).charging);
	CHECK(net.ReadMeters(true).fault);
}

TEST_CASE("LV faults: load short bypasses the useful load and persists through fuse replacement")
{
	Circuit net;
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const load{net.AddPowerLoad(Bus::control, 100, 70, 10).value()};
	CHECK_FALSE(net.SetFaults(source, {.shortOhms = 1}));
	CHECK_FALSE(net.SetFaults(load, {.extraOhms = 1}));
	CHECK_FALSE(net.SetFaults(load, {.open = true}));
	CHECK_FALSE(net.SetFaults(load, {.shortOhms = -1}));
	CHECK_FALSE(net.SetFaults(load, {.shortOhms = std::numeric_limits<double>::quiet_NaN()}));
	CHECK_FALSE(net.SetCellShorted(source, true));
	CHECK_FALSE(net.SetFaults(999, {}));
	REQUIRE(net.SetFuseI2t(load, 100));
	REQUIRE(net.SetFaults(load, {.shortOhms = 0.9}));
	REQUIRE(net.Update(true, 0.005));
	CHECK(net.Current(load) == Approx(100));
	CHECK(net.Output(load) == 0);
	CHECK(net.ReadMeters(true).fault);
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.FuseBlown(load));
	REQUIRE(net.ReplaceFuse(load));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.FuseBlown(load));
	REQUIRE(net.SetFaults(load, {}));
	CHECK(net.FuseBlown(load));
	REQUIRE(net.ReplaceFuse(load));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Output(load) == Approx(1));
	CHECK_FALSE(net.ReadMeters(true).fault);
}

TEST_CASE("LV fuse: compressor inrush survives and a shorted motor trips without producing torque")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 100, 0.1));
	auto config{pumpConfig()};
	config.fuseAmps = 45;
	REQUIRE(net.AddAuxiliaryCompressor(config));
	auto const &pump{*net.Compressor()};
	REQUIRE(net.SetFuseI2t(pump.motor, 2025));
	REQUIRE(net.SetCompressorSupply(true, 0, 6));
	SUBCASE("normal starting pulse")
	{
		REQUIRE(net.Update(true, 1));
		CHECK(pump.speed > 0);
		CHECK_FALSE(net.FuseBlown(pump.motor));
		CHECK(net.FuseHeat(pump.motor) > 0);
	}
	SUBCASE("short")
	{
		REQUIRE(net.SetFaults(pump.motor, {.shortOhms = 0.4}));
		REQUIRE(net.Update(true, 1));
		CHECK(pump.speed == 0);
		CHECK(net.FuseBlown(pump.motor));
		CHECK_FALSE(net.ContactorAt(pump.contactor).Closed());
	}
}

TEST_CASE("LV fleet: NiCd has its own state and an independent starter string")
{
	using NiCd = physics::AuxiliaryBatteryFor<physics::StorageTechnology::nickelCadmium>;
	static_assert(!std::same_as<NiCd::Snapshot, Nickel::Snapshot>);
	NiCd pack;
	auto &c{pack.config};
	c.cellCount = 20;
	c.capacityAh = 80;
	c.ocv = {{0, 1.1}, {0.5, 1.3}, {1, 1.4}};
	c.cellOhmicResistance = 0.001;
	c.discharge = {{0.0002, 1}, {0.0003, 10}};
	c.charge = {{0.0004, 2}, {0.0005, 20}};
	c.peakCurrent = 300;
	c.chargeCurrent = 40;
	c.minCellVoltage = 0.9;
	c.maxCellVoltage = 1.7;
	c.efficiencyEmpty = 0.95;
	c.efficiencyFull = 0.7;
	REQUIRE(pack.Initialize(0.5));
	Circuit net;
	auto const main{net.AddBattery(lead()).value()};
	auto const id{net.AddBattery(Bus::starter, pack).value()};
	auto const motor{net.AddStarter(Bus::starter, 0.18).value()};
	CHECK_FALSE(net.AddStarter(Bus::battery, 1));
	CHECK_FALSE(net.SetEnabled(motor, true));
	CHECK(net.Crank(1, 50, 0) == 0);
	REQUIRE(net.Update(true, 0.01));
	auto const &bank{std::get<NiCd>(net.BatteryAt(id))};
	CHECK(net.Current(main) == 0);
	CHECK(net.Current(id) == Approx(120));
	CHECK(net.Current(motor) == Approx(120));
	CHECK(net.ReadMeters(true).batteryCurrent == 0);
	CHECK(net.ReadMeters(true).capacityAh == Approx(30));
	CHECK(bank.StateOfCharge() == Approx(0.5 - 1.2 / (80 * 3600)).epsilon(1e-10));
	CHECK(net.Crank(1, 50, 10) == Approx(120));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Current(motor) < 100);
	net.StopCranking();
	REQUIRE(net.SetCellShorted(id, true));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Current(motor) == 0);
	CHECK(net.Reading(Bus::starter).voltage < 25);
	CHECK(net.Reading(Bus::battery).voltage == Approx(100));
	auto const before{bank.StateOfCharge()};
	REQUIRE(net.AddSource(Bus::starter, 27, 0.1));
	REQUIRE(net.Update(true, 0.1));
	CHECK(bank.StateOfCharge() > before);
}

TEST_CASE("LV fleet: one store supplies cranking and control simultaneously")
{
	Circuit net;
	auto const id{net.AddBattery(lead()).value()};
	auto const starter{net.AddStarter(Bus::battery, 2, 60).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(net.AddCurrentLoad(Bus::control, 10, 70));
	CHECK(net.Crank(1, 50, 0) == 0);
	REQUIRE(net.Update(true, 0.01));
	auto const amps{net.Current(starter)};
	CHECK(amps == Approx((100 - 2 - 0.1 * 10) / 2.1));
	CHECK(net.Current(id) == Approx(amps + 10));
	auto const &battery{std::get<Lead>(net.BatteryAt(id))};
	CHECK(battery.StateOfCharge() == Approx(0.5 - (amps + 10) * 0.01 / (60 * 3600)).epsilon(1e-10));
	REQUIRE(net.BlowFuse(starter));
	CHECK(net.Crank(1, 50, 0) == 0);
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Current(id) == Approx(10));
}

TEST_CASE("LV fleet: shaft and static supplies have separate input powers and block reverse current")
{
	using enum Circuit::DriveType;
	Circuit net;
	CHECK_FALSE(net.AddSupply(Bus::control, {diesel, 28, 0.1, 10, 1.1, 100, 500}));
	CHECK_FALSE(net.AddSupply(Bus::control, {axle, 28, 0.1, 10, 1, 100, 100}));
	CHECK_FALSE(net.SetInputs({-1, 0, 0}));
	auto const alternator{net.AddSupply(Bus::control, {diesel, 28, 0.1, 20, 0.8, 100, 500}).value()};
	auto const dynamo{net.AddSupply(Bus::auxiliary, {axle, 28, 0.1, 10, 0.7, 100, 300}).value()};
	auto const converter{net.AddSupply(Bus::converter, {staticConverter, 110, 0.1, 40, 0.9, 1500, 2000}).value()};
	REQUIRE(net.AddLoad(Bus::control, 2.7));
	REQUIRE(net.AddLoad(Bus::auxiliary, 1.3));
	REQUIRE(net.AddLoad(Bus::converter, 10.9));
	CHECK_FALSE(net.LimitSource(dynamo, 100));
	CHECK_FALSE(net.SetSource(alternator, 1, 1));
	REQUIRE(net.Update(true, 1));
	CHECK(net.LastBalance().sourceJ == 0);
	REQUIRE(net.SetInputs({500, -200, 3000}));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(alternator) == Approx(10));
	CHECK(net.Current(dynamo) == Approx(10));
	CHECK(net.Current(converter) == Approx(10));
	auto const &balance{net.LastBalance()};
	CHECK(balance.dieselInputJ == Approx(270 / 0.8));
	CHECK(balance.axleInputJ == Approx(130 / 0.7));
	CHECK(balance.lineInputJ == Approx(1090 / 0.9));
	CHECK(balance.axleInputJ + balance.dieselInputJ + balance.lineInputJ == Approx(balance.loadJ + balance.conversionLossJ));
	REQUIRE(net.SetInputs({0, 500, 1400}));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(dynamo) == Approx(10));
	CHECK(net.Current(converter) == 0);
	REQUIRE(net.AddSource(Bus::auxiliary, 36, 0.1));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(dynamo) == 0);
}

TEST_CASE("LV fleet: DC/DC draws its input from the local bus and accounts for losses only once")
{
	Circuit net;
	Circuit::SupplyConfig const dc{Circuit::DriveType::dcDc, 25, 0.1, 15, 0.8, 60, 85, Bus::control};
	CHECK_FALSE(net.AddSupply(Bus::control, dc));
	auto const supply{net.AddSupply(Bus::electronics, dc).value()};
	auto const feeder{net.AddSource(Bus::control, 100, 0.1).value()};
	REQUIRE(net.AddLoad(Bus::electronics, 2.4));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(supply) == Approx(10));
	CHECK(net.LastBalance().sourceJ == Approx(300));
	CHECK(net.LastBalance().conversionLossJ == Approx(60));
	CHECK(net.LastBalance().loadJ == Approx(300));
	CHECK(net.Reading(Bus::control).loadCurrent == Approx(net.Current(feeder)));
	REQUIRE(net.SetFaults(supply, {.open = true}));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(feeder) == 0);
	REQUIRE(net.SetFaults(supply, {}));
	REQUIRE(net.SetEnabled(feeder, false));
	REQUIRE(net.Update(true, 1));
	CHECK(net.Reading(Bus::electronics).voltage == 0);
}

TEST_CASE("LV fleet: a three-car train carries load, reverses flow and trips a remote fuse in the same step")
{
	Circuit a;
	Circuit b;
	Circuit c;
	auto const generator{a.AddSource(Bus::control, 100, 0.1).value()};
	auto const load{c.AddLoad(Bus::control, 9.7, 5).value()};
	std::array units{Circuit::Unit{&a, true}, Circuit::Unit{&b, false}, Circuit::Unit{&c, false}};
	std::array wires{Circuit::Cable{0, 1, Bus::control, 0.1}, Circuit::Cable{1, 2, Bus::control, 0.1}};
	auto const meltTime{std::log(4.0 / 3.0)};
	REQUIRE(c.SetFuseI2t(load, 25));
	REQUIRE(Circuit::UpdateConsist(units, wires, 0.1));
	CHECK(wires[0].current == Approx(10));
	CHECK(wires[1].current == Approx(10));
	CHECK(b.Reading(Bus::control).voltage == Approx(98));
	CHECK(c.Reading(Bus::control).voltage == Approx(97));
	CHECK(a.LastBalance().exportedJ + b.LastBalance().exportedJ + c.LastBalance().exportedJ == Approx(2));
	REQUIRE(Circuit::UpdateConsist(units, wires, 0.3));
	CHECK(c.FuseBlown(load));
	CHECK(wires[0].current == 0);
	CHECK(a.LastBalance().sourceJ == Approx(990 * (meltTime - 0.1)));
	CHECK(c.LastBalance().loadJ == Approx(970 * (meltTime - 0.1)));
	REQUIRE(a.SetEnabled(generator, false));
	REQUIRE(a.AddLoad(Bus::control, 9.7));
	REQUIRE(c.AddSource(Bus::control, 100, 0.1));
	REQUIRE(Circuit::UpdateConsist(units, wires, 0.1));
	CHECK(wires[0].current == Approx(-10));
	CHECK(wires[1].current == Approx(-10));
	REQUIRE(Circuit::UpdateConsist(units, std::span{wires}.first(1), 0.1));
	CHECK(a.Reading(Bus::control).voltage == 0);
	CHECK(c.Reading(Bus::control).voltage == Approx(100));
}

TEST_CASE("LV fleet: invalid wiring and a failed joint solve cannot advance a store or publish trial current")
{
	Circuit a;
	Circuit b;
	auto const id{a.AddBattery(lead()).value()};
	REQUIRE(a.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(b.AddPowerLoad(Bus::control, 500, 70));
	std::array units{Circuit::Unit{&a, true}, Circuit::Unit{&b, true}};
	std::array wires{Circuit::Cable{0, 1, Bus::control, 0.1, 123}};
	CHECK_FALSE(Circuit::UpdateConsist(units, wires, 1, 1));
	CHECK(wires[0].current == 123);
	CHECK(std::get<Lead>(a.BatteryAt(id)).StateOfCharge() == 0.5);
	REQUIRE(Circuit::UpdateConsist(units, wires, 1));
	CHECK(wires[0].current > 5);
	CHECK(std::get<Lead>(a.BatteryAt(id)).StateOfCharge() < 0.5);
	wires[0].ohms = 0;
	CHECK_FALSE(Circuit::UpdateConsist(units, wires, 1));
	units[1] = units[0];
	CHECK_FALSE(Circuit::UpdateConsist(units, {}, 1));
}

TEST_CASE("LV fleet: a weak DC/DC primary settles below regulation without switching between full power and zero")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 100, 20));
	REQUIRE(net.AddSupply(Bus::electronics, {Circuit::DriveType::dcDc, 25, 0.1, 15, 0.8, 60, 85, Bus::control}));
	REQUIRE(net.AddLoad(Bus::electronics, 2.4));
	REQUIRE(net.Update(true, 1));
	auto const input{net.Reading(Bus::control).voltage};
	auto const output{net.Reading(Bus::electronics).voltage};
	CHECK(input > 60);
	CHECK(input < 85);
	CHECK(output == Approx((input - 60) * 2.4 / 2.5));
	CHECK(net.LastBalance().sourceJ == Approx(input * (100 - input) / 20));
	CHECK(net.LastBalance().loadJ == Approx(net.LastBalance().sourceJ));
}

TEST_CASE("LV fleet: current-limited DC/DC finds the higher primary voltage near maximum transfer")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 120, 30));
	REQUIRE(net.AddSupply(Bus::electronics, {Circuit::DriveType::dcDc, 25, 0.1, 15, 0.8, 60, 85, Bus::control}));
	REQUIRE(net.AddLoad(Bus::electronics, 0.4));
	REQUIRE(net.Update(true, 1));
	// 112.5 W at the primary gives two roots, 45 V and 75 V. Only 75 V is above cut-in.
	CHECK(net.Reading(Bus::control).voltage == Approx(75));
	CHECK(net.Reading(Bus::electronics).voltage == Approx(6));
	CHECK(net.LastBalance().sourceJ == Approx(112.5));
}
