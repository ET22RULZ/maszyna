#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "eu07battery.h"
#include "vehicle.h"
#include "vehicle/aipower.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace
{
using Circuit = physics::LowVoltageCircuit;
using Bus = physics::LowVoltageBus;
using Nickel = test::Eu07Battery;
using Lead = physics::AuxiliaryBattery;
using doctest::Approx;

Nickel nickel(double const soc = 0.8)
{
	Nickel pack;
	pack.config = test::Eu07BatteryConfig();
	REQUIRE(pack.Initialize(soc));
	return pack;
}

// Synthetic cell curve. String size and capacity are supplied by each test.
Lead lead(int const cells, double const capacity)
{
	Lead pack;
	auto &c{pack.config};
	c.sectionCount = 1;
	c.cellsPerSection = cells;
	c.capacityAh = capacity;
	c.ocv = {{0, 1.90}, {0.5, 2.02}, {1, 2.12}};
	c.cellOhmicResistance = 0.0006;
	c.cellPolarizationResistance = 0.0002;
	c.timeConstant = 25;
	c.peakCurrent = 150;
	c.chargeCurrent = 60;
	c.chargeEfficiency = 0.9;
	c.minCellVoltage = 1.7;
	c.maxCellVoltage = 2.5;
	REQUIRE(pack.Initialize(0.8));
	return pack;
}
} // namespace

TEST_CASE("LV integration: 24 h isolated EU07 bank relaxes and self-discharges without feeding control")
{
	test::vehicle loco{test::definition::fiz("4e_v1/4e")};
	auto &net{loco->lowVoltage.Circuit()};
	auto const id{net.AddBattery(nickel()).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.04));
	REQUIRE(net.AddCurrentLoad(Bus::control, 3, 50));
	loco->lowVoltage.SwitchBattery(true);
	loco->UpdateBatteryVoltage(1);
	auto const &pack{std::get<Nickel>(net.BatteryAt(id))};
	auto const before{pack.StateOfCharge()};
	REQUIRE(pack.TakeSnapshot().cell.fastVoltage > 0);
	loco->lowVoltage.DisconnectBattery();
	loco->UpdateBatteryVoltage(24 * 3600);
	REQUIRE(loco->lowVoltage.CircuitSettled());
	CHECK(net.LastBalance().intervals == 1);
	CHECK(net.LastBalance().loadJ == 0);
	CHECK(net.LastBalance().batteryJ == 0);
	CHECK(net.Reading(Bus::control).voltage == 0);
	CHECK(pack.StateOfCharge() == Approx(before * 0.99).epsilon(1e-12));
	CHECK(std::abs(pack.TakeSnapshot().cell.slowVoltage) < 1e-12);
	CHECK(loco->lowVoltage.BatteryVoltage() == Approx(pack.TerminalVoltage()));
}

TEST_CASE("LV integration: open battery switch preserves direct loads, parallel current and thermal evolution")
{
	Circuit net;
	auto pack{nickel()};
	SUBCASE("thermal model")
	{
		pack.config.thermal = {75000, 5, 0.003};
		REQUIRE(pack.Initialize(0.8));
		REQUIRE(pack.SetAmbientTemperature(-10));
		auto const id{net.AddBattery(pack).value()};
		REQUIRE(net.Update(false, 10));
		CHECK(std::get<Nickel>(net.BatteryAt(id)).Condition().temperatureC < 20);
	}
	SUBCASE("unequal banks")
	{
		auto const full{net.AddBattery(pack).value()};
		auto const low{net.AddBattery(nickel(0.4)).value()};
		REQUIRE(net.Update(false, 10));
		CHECK(net.Current(full) > 0);
		CHECK(net.Current(full) == Approx(-net.Current(low)));
	}
	SUBCASE("direct load")
	{
		REQUIRE(net.AddBattery(pack));
		REQUIRE(net.AddLoad(Bus::battery, 20));
		REQUIRE(net.Update(false, 10));
		CHECK(net.LastBalance().loadJ > 4000);
	}
	CHECK(net.LastBalance().intervals == 1000);
}

// Long runs are explicitly selected like the EPA42 route trials.
TEST_CASE("LV endurance: EU07 control remains energized through 12 h at 3 A" * doctest::skip())
{
	test::vehicle loco{test::definition::fiz("4e_v1/4e")};
	auto &net{loco->lowVoltage.Circuit()};
	auto const id{net.AddBattery(nickel()).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.04));
	REQUIRE(net.AddCurrentLoad(Bus::control, 3, 50));
	loco->lowVoltage.SwitchBattery(true);
	loco->UpdateBatteryVoltage(12 * 3600);
	REQUIRE(loco->lowVoltage.CircuitSettled());
	auto const &pack{std::get<Nickel>(net.BatteryAt(id))};
	auto const rate{-std::log(0.99) / 24};
	auto const decay{std::exp(-12 * rate)};
	auto const remaining{48 * decay - 3 * (1 - decay) / rate};
	auto const &balance{net.LastBalance()};
	CHECK(pack.StateOfCharge() * 60 == Approx(remaining).epsilon(1e-8));
	CHECK(net.Reading(Bus::control).voltage > 80);
	CHECK(balance.batteryJ == Approx(balance.loadJ + balance.wireJ).epsilon(1e-8));
	CHECK(balance.wireJ == Approx(3 * 3 * 0.04 * 12 * 3600));
	MESSAGE("EU07 after 12 h: ", pack.StateOfCharge() * 60, " Ah, ", net.Reading(Bus::control).voltage, " V, ", balance.batteryJ / 3.6e6, " kWh");
}

TEST_CASE("LV endurance: stationary 93A lights draw the vehicle rating for 12 h" * doctest::skip())
{
	auto const definition{test::definition::fiz("11xa_v2/93a")};
	test::vehicle coach{definition};
	auto &net{coach->lowVoltage.Circuit()};
	REQUIRE(definition.text().find("AlterLCap=495") != std::string::npos);
	constexpr double capacity{495};
	auto const watts{1000 * coach->LightPower};
	REQUIRE(watts == Approx(560));
	auto const id{net.AddBattery(lead(12, capacity)).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.01));
	REQUIRE(net.AddPowerLoad(Bus::control, watts, 20));
	REQUIRE(net.AddSupply(Bus::control, {Circuit::DriveType::axle, 28, 0.05, 45, 0.8, 50, 180}));
	coach->lowVoltage.SwitchBattery(true);
	coach->UpdateBatteryVoltage(12 * 3600);
	REQUIRE(coach->lowVoltage.CircuitSettled());
	auto const &bank{std::get<Lead>(net.BatteryAt(id))};
	auto const &balance{net.LastBalance()};
	CHECK(balance.axleInputJ == 0);
	CHECK(balance.loadJ == Approx(watts * 12 * 3600).epsilon(1e-8));
	CHECK(balance.batteryJ == Approx(balance.loadJ + balance.wireJ).epsilon(1e-8));
	CHECK(bank.StateOfCharge() > 0.18);
	CHECK(bank.StateOfCharge() < 0.26);
	MESSAGE("93A after 12 h: ", bank.StateOfCharge() * capacity, " Ah, ", net.Reading(Bus::control).voltage, " V, ", balance.batteryJ / 3.6e6, " kWh");
	// At 20 km/h the axle turns at 115 rpm. The EMF is below the battery voltage.
	coach->SetSpeedForTest(-20);
	coach->UpdateBatteryVoltage(0.1);
	REQUIRE(coach->lowVoltage.CircuitSettled());
	CHECK(net.LastBalance().axleInputJ == 0);
	CHECK(net.Current(id) > 0);
	for (int const speed : {-40, 40})
	{
		coach->SetSpeedForTest(speed);
		coach->UpdateBatteryVoltage(0.1);
		REQUIRE(coach->lowVoltage.CircuitSettled());
		CHECK(net.LastBalance().axleInputJ > 0);
		CHECK(net.Current(id) < 0);
	}
}

namespace
{
struct Cycle
{
	double lineJ{};
	double batteryJ{};
	double loadJ{};
	double soc{};
	double voltage{};
};

Cycle cycle(int const fps)
{
	test::vehicle loco{test::definition::fiz("4e_v1/4e").set("Cntrl", "ConverterStart", "Manual")};
	auto &net{loco->lowVoltage.Circuit()};
	auto const id{net.AddBattery(nickel(0.65)).value()};
	auto const generator{net.AddRotaryConverter({1.2, 0.03, 18, 60, 0.95, 0.09, 110, 80, 0.25, 3, true}).value()};
	Circuit::ChargerConfig charger;
	charger.feederOhms = 0.1;
	charger.cableOhms = 0.1;
	charger.tripDelay = 0.015;
	charger.chargeAmps = 15;
	charger.bac = {110, 110, 2.2, 0.7, 0.2, 0.05, 0.03, 110, 0.001, "BAC"};
	REQUIRE(net.AddCharger(generator, charger));
	REQUIRE(net.AddLoad(Bus::control, 18));
	loco->lowVoltage.SwitchBattery(true);
	loco->UpdateBatteryVoltage(0);
	loco->ConverterSwitch(true, range_t::local);
	Cycle totals;
	for (int phase = 0; phase < 6; ++phase)
	{
		auto const live{phase % 2 == 0};
		loco->pantographCircuit.SetSupplyVoltage(live ? 3000 : 0);
		if (live)
			loco->lineBreaker.Close();
		else
			loco->lineBreaker.Open();
		loco->ConverterCheck(0.01);
		REQUIRE(loco->converter.IsRunning() == live);
		for (int frame = 0; frame < 5 * fps; ++frame)
		{
			loco->UpdateBatteryVoltage(1.0 / fps);
			REQUIRE(loco->lowVoltage.CircuitSettled());
			auto const &balance{net.LastBalance()};
			totals.lineJ += balance.rotary.inputJ;
			totals.batteryJ += balance.batteryJ;
			totals.loadJ += balance.loadJ;
			REQUIRE(balance.maxResidual <= 1e-8);
			REQUIRE(loco->lowVoltage.Is24vAvailable());
			if (!live)
				REQUIRE(balance.rotary.inputJ == 0);
		}
		CHECK(net.ContactorAt(*net.Charging()->bac).Closed() == live);
		CHECK_FALSE(net.FuseBlown(net.Charging()->cable));
		if (live)
			CHECK(net.Current(id) == Approx(-15).epsilon(0.001));
		else
			CHECK(net.Current(id) > 4);
	}
	totals.soc = std::get<Nickel>(net.BatteryAt(id)).StateOfCharge();
	totals.voltage = loco->lowVoltage.Voltage24v();
	MESSAGE(fps, " fps: line ", totals.lineJ, " J, battery ", totals.batteryJ, " J, loads ", totals.loadJ,
	        " J, SOC ", totals.soc * 100, "%, control ", totals.voltage, " V");
	return totals;
}
} // namespace

TEST_CASE("LV integration: three EU07 starts and dead sections at 15, 30, 60 and 144 frames per second")
{
	auto const reference{cycle(100)};
	for (int const fps : {15, 30, 60, 144})
	{
		CAPTURE(fps);
		auto const run{cycle(fps)};
		CHECK(run.lineJ == Approx(reference.lineJ).epsilon(0.005));
		CHECK(run.batteryJ == Approx(reference.batteryJ).epsilon(0.01));
		CHECK(run.loadJ == Approx(reference.loadJ).epsilon(0.005));
		CHECK(std::abs(run.soc - reference.soc) < 0.0001);
		CHECK(std::abs(run.voltage - reference.voltage) < 0.05);
	}
}

TEST_CASE("LV integration: EU07 pickup threshold responds to wear and temperature from -30 to +40 C")
{
	for (bool const worn : {false, true})
	{
		double previous{};
		for (int temp = -30; temp <= 40; temp += 10)
		{
			CAPTURE(temp);
			CAPTURE(worn);
			auto start{physics::BatteryStart::Fixed(0.8, temp)};
			if (worn)
			{
				start.capacitySOH = {0.8, 0.8};
				start.resistanceSOH = {1.5, 1.5};
			}
			Nickel pack;
			pack.config = test::Eu07BatteryConfig();
			pack.config.thermal = {75000, 5, 0.003};
			REQUIRE(pack.Initialize(start));
			Circuit net;
			auto const id{net.AddBattery(pack).value()};
			REQUIRE(net.Connect(Bus::battery, Bus::control, 0.02));
			REQUIRE(net.AddLoad(Bus::control, 1.65));
			auto const coil{net.AddContactor(Bus::control, {100, 100, 1, 0.8, 0.2, 0.05, 0.03, 0, 0.001, "Start"}).value()};
			REQUIRE(net.SetEnabled(coil, true));
			REQUIRE(net.Update(true, 0.2));
			auto const volts{net.Reading(Bus::control).voltage};
			auto const picked{net.ContactorAt(coil).Closed()};
			CHECK(volts >= previous);
			CHECK(picked == (volts > 80));
			if (temp == 20)
				CHECK(picked == !worn);
			CHECK(std::get<Nickel>(net.BatteryAt(id)).Condition().temperatureC >= temp);
			MESSAGE(temp, " C, worn ", worn, ", pickup ", picked, ", control ", volts, " V");
			previous = volts;
		}
	}
}

TEST_CASE("LV integration: ET22 switches two coils within the loaded up and down delays")
{
	test::vehicle loco{test::definition::fiz("et22_v3/201e-rn")};
	auto &net{loco->lowVoltage.Circuit()};
	REQUIRE(net.AddBattery(lead(55, 100)));
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.04));
	loco->lowVoltage.SwitchBattery(true);
	physics::Contactor::Config const config{110, 110, 2.2, 0.7, 0.2, 0.05, 0.03, 0, 0.001, "Test", true};
	auto const a{net.AddContactor(Bus::control, config).value()};
	auto const b{net.AddContactor(Bus::control, config).value()};
	REQUIRE(net.SetProgram({{{{}, {}}, {{7, 0}, {}}, {{8, 0}, {a, b}}}, {}}));
	loco->MainCtrlActualPos = 7;
	loco->UpdateBatteryVoltage(0.3);
	REQUIRE(net.Synchronized());
	loco->MainCtrlActualPos = 8;
	loco->UpdateBatteryVoltage(0.259);
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK_FALSE(net.ContactorAt(b).Closed());
	CHECK(net.Current(a) > 0.9);
	CHECK(net.Current(b) > 0.9);
	loco->UpdateBatteryVoltage(0.001);
	CHECK(net.ContactorAt(a).Closed());
	CHECK(net.ContactorAt(b).Closed());
	loco->MainCtrlActualPos = 7;
	loco->UpdateBatteryVoltage(0.049);
	CHECK(net.ContactorAt(a).Closed());
	CHECK(net.ContactorAt(b).Closed());
	loco->UpdateBatteryVoltage(0.001);
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK_FALSE(net.ContactorAt(b).Closed());
	CHECK(net.Synchronized());
}

TEST_CASE("LV integration: SM42 shaft generator takes over the control load then returns it to the battery")
{
	test::vehicle loco{test::definition::fiz("sm42_v1/6d1")};
	auto &net{loco->lowVoltage.Circuit()};
	auto const pack{net.AddBattery(lead(50, 100)).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.05));
	auto const generator{net.AddSupply(Bus::control, {Circuit::DriveType::diesel, 110,
	                                                 0.2, 91, 0.8, 150, 450}).value()};
	REQUIRE(net.AddLoad(Bus::control, 10));
	loco->lowVoltage.SwitchBattery(true);
	for (int const rpm : {0, 450, 750, 0})
	{
		loco->enrot = rpm / 60.0;
		loco->UpdateBatteryVoltage(0.5);
		REQUIRE(loco->lowVoltage.CircuitSettled());
		CHECK((net.Current(pack) < 0) == (rpm > 0));
		CHECK((net.Current(generator) > 0) == (rpm > 0));
		auto const &b{net.LastBalance()};
		CHECK(b.sourceJ == Approx(0.8 * b.dieselInputJ));
		CHECK(b.sourceJ + b.batteryJ == Approx(b.loadJ + b.wireJ));
	}
}

TEST_CASE("LV integration: EPA42 and ASF auxiliary loads never debit the traction store")
{
	for (bool const asf : {false, true})
	{
		CAPTURE(asf);
		auto const path{asf ? "tests/unit/data/asf-el16.fiz" : "docs/epa42_v1/epa42-test.fiz"};
		test::vehicle loco{test::definition::source(path), 0.0, "test", 1};
		REQUIRE(loco->TractionPack());
		auto const &traction{*loco->TractionPack()};
		auto &net{loco->lowVoltage.Circuit()};
		auto const id{net.AddBattery(lead(asf ? 28 : 55, 60)).value()};
		REQUIRE(net.Connect(Bus::battery, Bus::control, 0.02));
		REQUIRE(net.AddCurrentLoad(Bus::control, 4, 40));
		loco->BatterySwitch(true, range_t::local);
		loco->CabActivisation();
		loco.run(0.6);
		REQUIRE(loco->MainSwitch(true, range_t::local));
		REQUIRE(loco->DirectionForward());
		auto const &aux{std::get<Lead>(net.BatteryAt(id))};
		auto const before{aux.StateOfCharge()};
		auto const initial{traction.Section(0).chargeAh};
		loco->UpdateBatteryVoltage(2);
		REQUIRE(loco->lowVoltage.CircuitSettled());
		CHECK(traction.Section(0).chargeAh == initial);
		CHECK(before - aux.StateOfCharge() == Approx(8.0 / (60 * 3600)));
		loco->SetMainCtrlPos(1);
		loco->MainCtrlActualPos = 1;
		loco->lineContactors.Close();
		loco->SetSpeedForTest(0);
		auto const charged{aux.StateOfCharge()};
		loco->TractionForce(0.01);
		CHECK(traction.Current() > 0);
		CHECK(traction.Section(0).chargeAh < initial);
		CHECK(aux.StateOfCharge() == charged);
	}
}

TEST_CASE("LV integration: EN57 battery feeds an end car through the motor car until separation")
{
	test::consist train;
	auto &first{train.add(test::definition::fiz("en57_v1/5bgb"), 1).physics()};
	auto &middle{train.add(test::definition::fiz("en57_v1/6ba_840")).physics()};
	auto &last{train.add(test::definition::fiz("en57_v1/5bgaiii_led_spot")).physics()};
	for (auto *car : {&first, &middle, &last})
	{
		car->lowVoltage.config.controlJumperOhms = 0.025;
		for (auto const side : VehicleEnds)
		{
			car->Couplers[side].PowerFlag = Coupling::power24v;
			car->Couplers[side].PowerCoupling = Coupling::permanent;
		}
	}
	auto &source{first.lowVoltage.Circuit()};
	auto const id{source.AddBattery(lead(55, 100)).value()};
	REQUIRE(source.Connect(Bus::battery, Bus::control, 0.01));
	first.lowVoltage.SwitchBattery(true);
	REQUIRE(last.lowVoltage.Circuit().AddCurrentLoad(Bus::control, 10, 70));
	train.run(1);
	auto const &bank{std::get<Lead>(source.BatteryAt(id))};
	CHECK(bank.StateOfCharge() == Approx(0.8 - 10.0 / 360000).epsilon(1e-10));
	CHECK(first.lowVoltage.Voltage24v() - last.lowVoltage.Voltage24v() == Approx(1));
	auto const before{bank.StateOfCharge()};
	middle.Couplers[VehicleEnd::rear].PowerFlag = Coupling::none;
	train.run(1);
	CHECK(bank.StateOfCharge() == before);
	CHECK(last.lowVoltage.Voltage24v() == 0);
	CHECK(middle.lowVoltage.Voltage24v() > 100);
}

TEST_CASE("LV integration: 64 independent AI power monitors survive a common outage and staggered recovery")
{
	constexpr std::size_t count{64};
	std::vector<std::unique_ptr<test::vehicle>> fleet;
	std::array<ai_power::reporter, count> monitors;
	std::array<int, count> reports{};
	auto const definition{test::definition::fiz("4e_v1/4e").set("Cntrl", "ConverterStart", "Manual")};
	for (std::size_t i = 0; i < count; ++i)
	{
		auto &cab{fleet.emplace_back(std::make_unique<test::vehicle>(definition))->physics()};
		auto &net{cab.lowVoltage.Circuit()};
		REQUIRE(net.AddBattery(nickel()));
		REQUIRE(net.Connect(Bus::battery, Bus::control, 0.04));
		REQUIRE(net.AddCurrentLoad(Bus::control, 3, 50));
		REQUIRE(net.AddSupply(Bus::control, {Circuit::DriveType::staticConverter, 100, 0.3, 10, 0.9, 1500, 2000}));
		cab.lowVoltage.SwitchBattery(true);
		cab.UpdateBatteryVoltage(0);
		cab.ConverterSwitch(true, range_t::local);
	}
	for (int tick = 0; tick < 42; ++tick)
	{
		for (std::size_t i = 0; i < count; ++i)
		{
			auto &cab{fleet[i]->physics()};
			auto const power{tick >= 28 + static_cast<int>(i % 8)};
			cab.pantographCircuit.SetSupplyVoltage(power ? 3000 : 0);
			if (power)
				cab.lineBreaker.Close();
			else
				cab.lineBreaker.Open();
			cab.ConverterCheck(1);
			REQUIRE(cab.converter.IsRunning() == power);
			cab.UpdateBatteryVoltage(1);
			REQUIRE(cab.lowVoltage.CircuitSettled());
			REQUIRE(cab.lowVoltage.Is24vAvailable());
			auto const available{cab.pantographCircuit.SupplyVoltage() > 0};
			auto const state{ai_power::check({.collector = true, .power = available, .standing = true,
			                                  .pantographs_up = true, .wire = true})};
			if (auto const report{monitors[i].update(state, tick)})
			{
				CHECK(*report == ai_power::stall::no_voltage);
				++reports[i];
			}
			CHECK(cab.lowVoltage.Meters().charging == power);
		}
	}
	for (std::size_t i = 0; i < count; ++i)
	{
		CHECK(reports[i] == (28 + i % 8 > ai_power::report_delay ? 1 : 0));
		CHECK(fleet[i]->physics().lowVoltage.Meters().soc == Approx(fleet[i % 8]->physics().lowVoltage.Meters().soc));
	}
	CHECK(fleet.front()->physics().lowVoltage.Meters().soc > fleet.back()->physics().lowVoltage.Meters().soc);
}

TEST_CASE("LV endurance: EU07 C5 calibration through the complete battery cable and load" * doctest::skip())
{
	Circuit net;
	auto const id{net.AddBattery(nickel(1)).value()};
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.04, 60));
	REQUIRE(net.AddCurrentLoad(Bus::control, 12, 60));
	double joules{};
	double lastLoaded{};
	double seconds{};
	for (int tick = 0; tick < 18100; ++tick)
	{
		REQUIRE(net.Update(true, 1));
		auto const &balance{net.LastBalance()};
		// Cable loss gives the loaded fraction of the last second even after cutoff.
		auto const duration{balance.wireJ / (12 * 12 * 0.04)};
		joules += balance.batteryJ;
		seconds += duration;
		if (net.Current(id) > 0)
			lastLoaded = net.Reading(Bus::battery).voltage;
		if (duration < 0.99999)
			break;
	}
	auto const mean{joules / (12 * seconds)};
	MESSAGE("EU07 C5: ", seconds, " s, ", seconds / 300, " Ah, mean ", mean, " V, last ", lastLoaded, " V, ", joules / 3.6e6, " kWh");
	CHECK(seconds == Approx(18000).epsilon(0.002));
	CHECK(mean == Approx(86.4).epsilon(0.002));
	CHECK(lastLoaded == Approx(72).epsilon(0.001));
	CHECK(net.Current(id) == 0);
}
