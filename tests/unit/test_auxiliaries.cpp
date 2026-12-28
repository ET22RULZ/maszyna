#include "stdafx.h"
#include "doctest.h"
#include "scenario.h"
#include "consist.h"
#include "vehicle.h"

// characterisation of the auxiliary circuits of vehicles: the battery drained and charged, and the air of the
// pantographs kept in their own tank, whose pressure switch opens the line breaker, each in a scenario on real
// vehicles recorded in golden traces (data/golden/auxiliaries/)

using test::scenario;
using namespace test::channels;

namespace {

std::vector<test::channel> auxiliaries() {
	return {
	    {"BatteryVoltage", [](auto const &M) { return M.lowVoltage.BatteryVoltage(); }},
	    {"Battery", [](auto const &M) { return M.lowVoltage.IsBatteryOn() ? 1.0 : 0.0; }},
	    {"ConverterFlag", [](auto const &M) { return M.converter.IsRunning() ? 1.0 : 0.0; }},
	    {"Power110vIsAvailable", [](auto const &M) { return M.lowVoltage.Is110vAvailable() ? 1.0 : 0.0; }},
	    {"PantPress", [](auto const &M) { return M.pantographAir.Pressure(); }},
	    {"PantVolume", [](auto const &M) { return M.pantographAir.Volume(); }},
	    {"PantCompFlag", [](auto const &M) { return M.pantographAir.IsCompressorRunning() ? 1.0 : 0.0; }},
	    {"PantPressSwitchActive", [](auto const &M) { return M.pantographAir.IsPressureSwitchPrimed() ? 1.0 : 0.0; }},
	    {"PantPressLockActive", [](auto const &M) { return M.pantographAir.IsPressureLockActive() ? 1.0 : 0.0; }},
	};
}

} // namespace

TEST_CASE("auxiliaries: the battery drained by the lights and the pantographs' compressor, until nothing starts") {
	// without the converter the battery falls quickly to 90 V, then slowly as the lights and the small compressor
	// draw on it; at 70 V (110 / 1.57) it opens the line breaker, and the locomotive doesn't start again
	scenario scenario{"auxiliaries/battery/eu07 drained", traction() + auxiliaries()};
	scenario.add("4e_v1/4e", 1);
	REQUIRE(scenario.start_up());
	auto &eu07{scenario.cab()};
	REQUIRE(eu07.lowVoltage.BatteryVoltage() == doctest::Approx(eu07.lowVoltage.config.nominalBatteryVoltage));
	scenario.act("converter off, lights on, small compressor on");
	eu07.ConverterSwitch(false);
	eu07.SetLitLights(VehicleEnd::front, 1 | 2 | 4);
	eu07.SetLitLights(VehicleEnd::rear, 16);
	eu07.pantographAir.SwitchCompressor(true);
	scenario.wait(30.0);
	CHECK(eu07.lowVoltage.BatteryVoltage() < 0.83 * eu07.lowVoltage.config.nominalBatteryVoltage);
	CHECK(eu07.lineBreaker.IsClosed());
	scenario.wait(5000.0);
	CHECK(eu07.lowVoltage.BatteryVoltage() < eu07.lowVoltage.config.nominalBatteryVoltage / 1.57);
	CHECK_FALSE(eu07.lineBreaker.IsClosed());
	scenario.act("start up again");
	CHECK_FALSE(scenario.start_up());
	CHECK(eu07.lowVoltage.BatteryVoltage() < eu07.lowVoltage.config.nominalBatteryVoltage / 1.57);
	scenario.check();
}

TEST_CASE("auxiliaries: the battery switched off, and charged by the converter") {
	scenario scenario{"auxiliaries/battery/eu07 switched off", traction() + auxiliaries()};
	scenario.add("4e_v1/4e", 1);
	REQUIRE(scenario.start_up());
	auto &eu07{scenario.cab()};
	scenario.act("converter off");
	eu07.ConverterSwitch(false);
	scenario.wait(10.0);
	auto const discharged{eu07.lowVoltage.BatteryVoltage()};
	CHECK(discharged < 0.83 * eu07.lowVoltage.config.nominalBatteryVoltage);
	// the converter charges it back at once
	scenario.act("converter on");
	eu07.ConverterSwitch(true);
	scenario.wait(10.0);
	CHECK(eu07.lowVoltage.BatteryVoltage() == doctest::Approx(eu07.lowVoltage.config.nominalBatteryVoltage));
	// switched off, the battery falls to 90 V at once, then holds
	scenario.act("battery off");
	eu07.MainSwitch(false);
	eu07.ConverterSwitch(false);
	eu07.BatterySwitch(false);
	scenario.wait(10.0);
	CHECK(eu07.lowVoltage.BatteryVoltage() == doctest::Approx(discharged).epsilon(0.01));
	scenario.check();
}

TEST_CASE("auxiliaries: the pantographs on their own tank, leaking until the pressure switch opens the line breaker") {
	// the pantographs cut off the main reservoir (bPantKurek3 off) are held up by the air of their own small tank,
	// which leaks; under MinPress the pressure switch, primed at 4.6 bar, opens the line breaker. the small
	// compressor pumps the tank up to 4.8 bar, priming the switch again. (an electric unit's switch turns its
	// converter off instead; the EW58's pantographs have an automatic valve to the main reservoir, which keeps
	// their tank up)
	scenario scenario{"auxiliaries/pantograph tank/eu07", traction() + auxiliaries()};
	scenario.add("4e_v1/4e", 1);
	REQUIRE(scenario.start_up());
	auto &eu07{scenario.cab()};
	// started up on the small compressor, the tank gets joined to the main reservoir, which primes the switch
	scenario.act("tank joined to the main reservoir");
	eu07.pantographAir.ConnectToMainReservoir(true);
	scenario.wait(30.0);
	REQUIRE(eu07.pantographAir.IsPressureSwitchPrimed());
	scenario.act("tank cut off the main reservoir");
	eu07.pantographAir.ConnectToMainReservoir(false);
	eu07.pantographAir.SwitchCompressor(false);
	scenario.wait(600.0);
	CHECK(eu07.pantographAir.Pressure() < eu07.EnginePowerSource.CollectorParameters.MinPress);
	CHECK_FALSE(eu07.pantographAir.IsPressureSwitchPrimed());
	CHECK_FALSE(eu07.lineBreaker.IsClosed());
	scenario.act("small compressor on");
	eu07.pantographAir.SwitchCompressor(true);
	for (int i = 0; i < 60 && eu07.pantographAir.IsCompressorRunning(); ++i) {
		scenario.wait(10.0);
	}
	CHECK_FALSE(eu07.pantographAir.IsCompressorRunning());
	CHECK(eu07.pantographAir.Pressure() >= 4.6); // stopped at 4.8, leaking since
	CHECK(eu07.pantographAir.IsPressureSwitchPrimed());
	scenario.check();
}

TEST_CASE("auxiliaries: a wired EU07 uses measured bus voltages throughout the vehicle step")
{
	using Bus = physics::LowVoltageBus;
	test::vehicle engine{test::definition::fiz("4e_v1/4e")};
	auto &supply{engine->lowVoltage};
	auto &circuit{supply.Circuit()};
	CHECK_FALSE(supply.HasCircuit());
	auto const battery{circuit.AddSource(Bus::battery, 100, 0.1)};
	REQUIRE(battery.has_value());
	REQUIRE(circuit.Connect(Bus::battery, Bus::control, 0.1).has_value());
	REQUIRE(circuit.AddLoad(Bus::control, 9.8).has_value());
	engine->BatterySwitch(true, range_t::local);
	engine.run(0.1);
	CHECK(supply.BatteryVoltage() == doctest::Approx(99));
	CHECK(supply.Voltage24v() == doctest::Approx(98));
	CHECK(supply.Is24vAvailable());
	CHECK_FALSE(supply.Is110vAvailable());

	engine->BatterySwitch(false, range_t::local);
	engine.run(0.1);
	CHECK(supply.BatteryVoltage() == doctest::Approx(100));
	CHECK_FALSE(supply.IsAvailable());
	CHECK(supply.Voltage24v() == 0);

	REQUIRE(circuit.AddSource(Bus::converter, 110, 0.1).has_value());
	REQUIRE(circuit.Connect(Bus::converter, Bus::control, 0.1).has_value());
	engine.run(0.1);
	CHECK(supply.Voltage24v() == doctest::Approx(107.8));
	CHECK(supply.Is110vAvailable());
	CHECK(circuit.Current(*battery) == 0);
}

TEST_CASE("auxiliaries: the EU07 vehicle passes simulation time to the battery exactly once")
{
	using Bus = physics::LowVoltageBus;
	test::vehicle engine{test::definition::fiz("4e_v1/4e")};
	auto &supply{engine->lowVoltage};
	auto &net{supply.Circuit()};
	physics::AuxiliaryBattery lead;
	auto &c{lead.config};
	c.sectionCount = 1;
	c.cellsPerSection = 50;
	c.capacityAh = 60;
	c.ocv = {{0, 2}, {1, 2}};
	c.cellOhmicResistance = 0.002;
	c.timeConstant = 10;
	c.peakCurrent = 80;
	c.minCellVoltage = 1.7;
	c.maxCellVoltage = 2.45;
	REQUIRE(lead.Initialize(0.5));
	auto const pack{net.AddBattery(std::move(lead))};
	REQUIRE(pack);
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.1));
	REQUIRE(net.AddCurrentLoad(Bus::control, 10, 50));
	engine->BatterySwitch(true, range_t::local);
	engine.run(1);
	CHECK(supply.Voltage24v() == doctest::Approx(98));
	CHECK(std::get<physics::AuxiliaryBattery>(net.BatteryAt(*pack)).TakeSnapshot().deliveredKwh * 3.6e6 == doctest::Approx(990));
	engine->BatterySwitch(false, range_t::local);
	engine.run(1);
	CHECK_FALSE(supply.IsAvailable());
	CHECK(std::get<physics::AuxiliaryBattery>(net.BatteryAt(*pack)).TakeSnapshot().deliveredKwh * 3.6e6 == doctest::Approx(990));
}

TEST_CASE("auxiliaries: the coil table observes actual positions without driving the line contactors")
{
	test::vehicle eu07{test::definition::fiz("4e_v1/4e")};
	auto &net{eu07->lowVoltage.Circuit()};
	REQUIRE(net.AddSource(physics::LowVoltageBus::control, 65, 0.1));
	physics::Contactor::Config const config{110, 110, 2.2, 0.7, 0.2, 0.05, 0.03};
	auto const coil{net.AddContactor(physics::LowVoltageBus::control, config).value()};
	REQUIRE(net.SetProgram({{{{}, {}}, {{2, 0}, {}}, {{2, 1}, {coil}}}, {}}));
	eu07->SetMainCtrlPos(4);
	eu07->MainCtrlActualPos = 2;
	eu07->ScndCtrlActualPos = 0;
	auto const before{eu07->lineContactors.IsClosed()};
	eu07->UpdateBatteryVoltage(0.1);
	CHECK_FALSE(net.Commanded(coil));
	eu07->ScndCtrlActualPos = 1;
	eu07->UpdateBatteryVoltage(0.2);
	REQUIRE(eu07->lowVoltage.CircuitSettled());
	CHECK(net.Commanded(coil));
	CHECK_FALSE(net.ContactorAt(coil).Closed());
	CHECK(eu07->MainCtrlActualPos == 2);
	CHECK(eu07->MainCtrlPos() == 4);
	CHECK(eu07->ScndCtrlActualPos == 1);
	CHECK(eu07->lineContactors.IsClosed() == before);
}

TEST_CASE("auxiliaries: SCDelay and SCDDelay set phase times even with an unresponsive winding")
{
	auto definition{test::definition::fiz("4e_v1/4e")};
	double down{};
	SUBCASE("explicit SCDDelay")
	{
		down = 0.05;
	}
	SUBCASE("missing SCDDelay inherits SCDelay")
	{
		definition.remove("Cntrl", "SCDDelay");
		down = 0.26;
	}
	test::vehicle eu07{definition};
	REQUIRE(eu07->CtrlDelay == doctest::Approx(0.26));
	REQUIRE(eu07->CtrlDownDelay == doctest::Approx(down));
	auto &net{eu07->lowVoltage.Circuit()};
	REQUIRE(net.AddSource(physics::LowVoltageBus::control, 65, 0.1));
	physics::Contactor::Config const config{110, 110, 2.2, 0.7, 0.2, 0.05, 0.03};
	auto const coil{net.AddContactor(physics::LowVoltageBus::control, config).value()};
	physics::LowVoltageCircuit::Program table;
	table.rows = {{{}, {}}, {{7, 0}, {}}, {{8, 0}, {coil}}, {{9, 0}, {}}};
	table.transitions = {{{7, 0}, {8, 0}, {{{}, {}, {}, 0.4}, {{coil}, {coil}, {}, 1.0}}},
	                     {{9, 0}, {8, 0}, {{{}, {}, {}, 0.4}}}};
	REQUIRE(net.SetProgram(table));
	eu07->MainCtrlActualPos = 7;
	eu07->UpdateBatteryVoltage(0.01);
	eu07->MainCtrlActualPos = 8;
	eu07->UpdateBatteryVoltage(0.103);
	CHECK_FALSE(net.Commanded(coil));
	eu07->UpdateBatteryVoltage(0.002);
	CHECK(net.Commanded(coil));
	eu07->UpdateBatteryVoltage(0.15);
	CHECK_FALSE(net.Synchronized());
	eu07->MainCtrlActualPos = 9;
	eu07->UpdateBatteryVoltage(0.1);
	CHECK(net.ObservedPosition().main == 9);
	CHECK(net.InTransition());
	CHECK(eu07->MainCtrlActualPos == 9);
	eu07->MainCtrlActualPos = 0;
	eu07->UpdateBatteryVoltage(0.1);
	eu07->MainCtrlActualPos = 9;
	eu07->UpdateBatteryVoltage(0.1);
	eu07->MainCtrlActualPos = 8;
	eu07->UpdateBatteryVoltage(0.4 * down - 0.001);
	CHECK_FALSE(net.Commanded(coil));
	eu07->UpdateBatteryVoltage(0.002);
	CHECK(net.Commanded(coil));
	CHECK_FALSE(net.Synchronized());
}

TEST_CASE("auxiliaries: the 4E starting contacts use the loaded SCDelay and SCDDelay in both directions")
{
	test::vehicle eu07{test::definition::fiz("4e_v1/4e")};
	auto &net{eu07->lowVoltage.Circuit()};
	using Bus = physics::LowVoltageBus;
	REQUIRE(net.AddSource(Bus::control, 110, 0.1));
	physics::Contactor::Config config{110, 110, 2.2, 0.7, 0.2, 0.05, 0.03};
	config.startingContactor = true;
	auto const a{net.AddContactor(Bus::control, config).value()};
	auto const b{net.AddContactor(Bus::control, config).value()};
	REQUIRE(net.SetProgram({{{{}, {}}, {{7, 0}, {a}}, {{8, 0}, {b}}}, {}}));
	eu07->MainCtrlActualPos = 7;
	eu07->UpdateBatteryVoltage(0.3);
	REQUIRE(net.Synchronized());
	eu07->MainCtrlActualPos = 8;
	eu07->UpdateBatteryVoltage(0.259);
	CHECK(net.ContactorAt(a).Closed());
	CHECK_FALSE(net.ContactorAt(b).Closed());
	eu07->UpdateBatteryVoltage(0.001);
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK(net.ContactorAt(b).Closed());
	eu07->MainCtrlActualPos = 7;
	eu07->UpdateBatteryVoltage(0.049);
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK(net.ContactorAt(b).Closed());
	eu07->UpdateBatteryVoltage(0.001);
	CHECK(net.ContactorAt(a).Closed());
	CHECK_FALSE(net.ContactorAt(b).Closed());
	CHECK(net.Synchronized());
}

TEST_CASE("auxiliaries: 4E draws the motor input once from the line and coasts with the breaker open")
{
	test::vehicle engine{test::definition::fiz("4e_v1/4e").set("Cntrl", "ConverterStart", "Manual")};
	auto &cab{engine.physics()};
	auto &net{cab.lowVoltage.Circuit()};
	using Bus = physics::LowVoltageBus;
	physics::RotaryConverter::Config const config{1.2, 0.03, 18, 60, 0.95, 0.09, 110, 80, 0.25, 3};
	REQUIRE(net.AddRotaryConverter(config));
	REQUIRE(net.AddSource(Bus::control, 100, 0.1));
	REQUIRE(net.AddLoad(Bus::converter, 2.2));
	cab.pantographCircuit.SetSupplyVoltage(3000);
	cab.lineBreaker.Close();
	cab.ConverterSwitch(true, range_t::local);
	cab.ConverterCheck(0.01);
	REQUIRE(cab.converter.IsRunning());
	auto const initial{cab.CatenaryCurrent()};
	cab.UpdateBatteryVoltage(0.01);
	REQUIRE(cab.lowVoltage.CircuitSettled());
	CHECK(cab.CatenaryCurrent() - initial == doctest::Approx(net.LastBalance().rotary.inputJ / 30));
	CHECK(cab.CatenaryCurrent() - initial > 45);
	cab.UpdateBatteryVoltage(3);
	CHECK(net.Reading(Bus::converter).voltage == doctest::Approx(110).epsilon(0.001));
	cab.lineBreaker.Open();
	cab.ConverterCheck(0.01);
	CHECK_FALSE(cab.converter.IsRunning());
	auto const before{cab.CatenaryCurrent()};
	cab.UpdateBatteryVoltage(0.2);
	CHECK(cab.CatenaryCurrent() == before);
	CHECK(net.LastBalance().rotary.inputJ == 0);
	CHECK(net.LastBalance().rotary.outputJ > 0);
	CHECK(cab.lowVoltage.Is110vAvailable());
}

TEST_CASE("auxiliaries: wired 4E pump fills only the isolated tank and trips the governor")
{
	using Circuit = physics::LowVoltageCircuit;
	test::vehicle engine{test::definition::fiz("4e_v1/4e")};
	auto &net{engine->lowVoltage.Circuit()};
	auto &tank{engine->pantographAir};
	REQUIRE(net.AddSource(Circuit::Bus::battery, 100, 0.1));
	REQUIRE(net.Connect(Circuit::Bus::battery, Circuit::Bus::control, 0.01));
	REQUIRE(net.AddAuxiliaryCompressor({{100, 100, 2, 0.7, 0.2, 0.05, 0.03, 0, 0.001, "Pump"},
	                                    1.8, 0.4, 0.05, 1, 0.00004, 0.6, 0.1, 60}));
	auto const &pump{*net.Compressor()};
	engine->BatterySwitch(true, range_t::local);
	tank.Empty();
	tank.ConnectToMainReservoir(false);
	tank.SwitchCompressor(true);
	engine.run(0.04);
	CHECK_FALSE(tank.IsCompressorRunning());
	CHECK(tank.Pressure() == 0);
	engine.run(2);
	REQUIRE(engine->lowVoltage.CircuitSettled());
	CHECK(tank.IsCompressorRunning());
	CHECK(net.Current(pump.motor) > 0);
	CHECK(tank.Pressure() > 0);
	CHECK(tank.Pressure() == doctest::Approx(pump.pressure));
	CHECK(tank.Volume() == doctest::Approx(0.1 * (1 + pump.pressure)));
	engine->UpdatePantVolume(5);
	CHECK(tank.Pressure() == doctest::Approx(pump.pressure));
	// A single long step includes both reaching cutoff and leaking below the priming pressure.
	engine->UpdateBatteryVoltage(120);
	REQUIRE(engine->lowVoltage.CircuitSettled());
	CHECK(net.LastBalance().poweredPressurePeak >= 4.8);
	CHECK(tank.Pressure() < 4.6);
	CHECK_FALSE(tank.IsCompressorRunning());
	CHECK(tank.IsPressureSwitchPrimed());
	CHECK(tank.Pressure() >= 4.5);
	tank.ConnectToMainReservoir(true);
	engine->UpdateBatteryVoltage(0.1);
	CHECK(pump.flow == 0);
	CHECK(tank.Pressure() == doctest::Approx(std::min(engine->PantographAirSupplyNow().mainReservoirPressure,
	                                                engine->PantographAirSupplyNow().maxPressure)));
}

TEST_CASE("auxiliaries: wired 4E pantograph valves need real coil pickup and retain a short command")
{
	using Circuit = physics::LowVoltageCircuit;
	using Valve = Circuit::PantographValve;
	test::vehicle engine{test::definition::fiz("4e_v1/4e")};
	auto &net{engine->lowVoltage.Circuit()};
	auto &front{engine->pantographs[VehicleEnd::front]};
	REQUIRE(net.AddSource(Circuit::Bus::battery, 100, 0.1));
	REQUIRE(net.Connect(Circuit::Bus::battery, Circuit::Bus::control, 0.01));
	physics::Contactor::Config const coil{100, 100, 2, 0.7, 0.2, 0.05, 0.03};
	auto const common{net.AddPantographValve(Valve::common, coil).value()};
	auto const individual{net.AddPantographValve(Valve::front, coil).value()};
	engine->BatterySwitch(true, range_t::local);
	engine->UpdateBatteryVoltage(0.01);
	engine->OperatePantographsValve(operation_t::enable, range_t::local);
	engine->OperatePantographValve(VehicleEnd::front, operation_t::enable, range_t::local);
	engine->PantographsCheck(0.01);
	engine->UpdateBatteryVoltage(0.02);
	CHECK(net.Current(common) > 0);
	CHECK(net.Current(individual) > 0);
	CHECK_FALSE(front.is_active);
	engine->OperatePantographValve(VehicleEnd::front, operation_t::none, range_t::local);
	engine->PantographsCheck(0.01);
	engine->UpdateBatteryVoltage(0.2);
	CHECK(front.is_active);
	CHECK(front.valve.is_active);
	engine->BatterySwitch(false, range_t::local);
	engine->UpdateBatteryVoltage(0.01);
	CHECK(front.is_active);
	engine->UpdateBatteryVoltage(0.2);
	CHECK_FALSE(front.is_active);
	CHECK_FALSE(front.valve.is_active);
	CHECK(net.Current(common) == 0);
}

TEST_CASE("auxiliaries: LV lamps follow actual switches by end, preserve afterglow and reject signal boards")
{
	using Device = physics::LowVoltageSupply::Device;
	using Bus = physics::LowVoltageBus;
	test::vehicle engine{test::definition::fiz("4e_v1/4e")};
	auto &supply{engine->lowVoltage};
	auto &net{supply.Circuit()};
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const left{net.AddBulb(Bus::control, {100, 100, 0.1, 0.05}).value()};
	auto const rear{net.AddPowerLoad(Bus::control, 20, 70).value()};
	auto const interior{net.AddBulb(Bus::control, {100, 50, 0.1, 0.05}).value()};
	CHECK_FALSE(supply.Wire(Device::frontLight, source, light::headlight_upper));
	CHECK_FALSE(supply.Wire(Device::frontLight, left, light::rearendsignals));
	CHECK_FALSE(supply.Wire(Device::frontLight, left, light::headlight_left | light::headlight_right));
	REQUIRE(supply.Wire(Device::frontLight, left, light::headlight_left));
	CHECK_FALSE(supply.Wire(Device::rearLight, left, light::redmarker_left));
	CHECK_FALSE(supply.Wire(Device::frontLight, rear, light::headlight_left));
	REQUIRE(supply.Wire(Device::rearLight, rear, light::redmarker_left));
	REQUIRE(supply.Wire(Device::compartment, interior));
	engine->SetLitLights(VehicleEnd::front, light::headlight_left | light::redmarker_left);
	engine->SetLitLights(VehicleEnd::rear, light::rearendsignals);
	engine->UpdateBatteryVoltage(1);
	CHECK(net.Current(left) > 0);
	CHECK(net.Current(rear) == 0);
	CHECK(supply.Level(Device::frontLight, 0, light::headlight_left) > 0.98);
	CHECK(supply.Level(Device::frontLight, 0.4, light::headlight_right) == 0.4);
	engine->CompartmentLights.is_enabled = true;
	engine->CompartmentLights.is_disabled = false;
	engine->LightsCheck(0.01);
	engine->SetLitLights(VehicleEnd::rear, light::redmarker_left);
	engine->UpdateBatteryVoltage(1);
	CHECK(net.Current(rear) > 0);
	CHECK(engine->CompartmentLights.intensity == doctest::Approx(net.Output(interior)));
	CHECK(engine->CompartmentLights.intensity > 0.95);
	REQUIRE(net.SetEnabled(source, false));
	engine->UpdateBatteryVoltage(0.01);
	CHECK(net.Current(left) == 0);
	CHECK(net.Output(left) > 0);
	CHECK(net.Output(rear) == 0);
	engine->UpdateBatteryVoltage(1);
	CHECK(engine->CompartmentLights.intensity < 1e-6);
}

TEST_CASE("auxiliaries: LV radio modes, heater, ETCS, vigilance and door drive share the control supply")
{
	using Supply = physics::LowVoltageSupply;
	using Device = Supply::Device;
	using Bus = physics::LowVoltageBus;
	test::vehicle engine{test::definition::fiz("4e_v1/4e")};
	auto &supply{engine->lowVoltage};
	auto &net{supply.Circuit()};
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const connect = [&net, &supply](Device role, double amps) {
		auto const id{net.AddCurrentLoad(Bus::control, amps, 50).value()};
		REQUIRE(supply.Wire(role, id));
		return id;
	};
	auto const radio{connect(Device::radioIdle, 0.1)};
	auto const rx{connect(Device::radioReceive, 0.2)};
	auto const tx{connect(Device::radioTransmit, 0.9)};
	auto const door{connect(Device::doors, 3)};
	auto const security{connect(Device::security, 1)};
	auto const etcs{net.AddPowerLoad(Bus::control, 100, 70).value()};
	auto const heater{net.AddLoad(Bus::control, 25).value()};
	REQUIRE(supply.Wire(Device::etcs, etcs));
	REQUIRE(supply.Wire(Device::windowHeat, heater));
	engine->CabActive = 1;
	engine->SetRadio(true);
	engine->SetRadioFuse(true);
	engine->atp.config.etcsLevel1 = true;
	engine->Doors.voltage = 24;
	engine->UpdateBatteryVoltage(0.1);
	CHECK(net.Current(radio) == doctest::Approx(0.1));
	CHECK(net.Current(heater) == 0);
	CHECK(net.Current(door) == 0);
	CHECK(net.Current(security) == doctest::Approx(1));
	CHECK(net.Current(etcs) * supply.Voltage24v() == doctest::Approx(100));
	supply.SwitchWindowHeat(true);
	supply.SetRadioMode(Supply::RadioMode::receive);
	engine->Doors.instances[0].is_opening = true;
	engine->UpdateBatteryVoltage(0.1);
	CHECK(net.Current(door) == doctest::Approx(3));
	CHECK(net.Current(rx) == doctest::Approx(0.2));
	CHECK(net.Current(tx) == 0);
	CHECK(net.Current(heater) == doctest::Approx(supply.Voltage24v() / 25));
	supply.SetRadioMode(Supply::RadioMode::transmit);
	engine->UpdateBatteryVoltage(0.1);
	CHECK(net.Current(rx) == 0);
	CHECK(net.Current(tx) == doctest::Approx(0.9));
	CHECK(net.Current(source) == doctest::Approx(5 + net.Current(heater) + net.Current(etcs)));
	engine->SetRadioFuse(false);
	engine->UpdateBatteryVoltage(0.1);
	CHECK(net.Current(radio) == 0);
	CHECK(net.Current(tx) == 0);
	REQUIRE(net.SetEnabled(source, false));
	engine->UpdateBatteryVoltage(0.1);
	CHECK(net.Reading(Bus::control).loadCurrent == 0);
	CHECK_FALSE(supply.IsAvailable());
}

TEST_CASE("auxiliaries: LV powers only the Hasler backlight through the instrument switch")
{
	using Device = physics::LowVoltageSupply::Device;
	using Bus = physics::LowVoltageBus;
	test::vehicle engine{test::definition::fiz("4e_v1/4e")};
	auto &supply{engine->lowVoltage};
	auto &net{supply.Circuit()};
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const lamp{net.AddBulb(Bus::control, {100, 5, 0.1, 0.05}).value()};
	REQUIRE(supply.Wire(Device::hasler, lamp));
	engine->CabActive = 1;
	engine->UpdateBatteryVoltage(1);
	CHECK(net.Reading(Bus::control).loadCurrent == 0);
	supply.SwitchInstruments(true);
	engine->UpdateBatteryVoltage(1);
	CHECK(net.Current(lamp) == doctest::Approx(0.05).epsilon(0.001));
	CHECK(supply.Level(Device::hasler, 0) > 0.99);
	REQUIRE(net.SetEnabled(source, false));
	engine->UpdateBatteryVoltage(1);
	CHECK(net.Current(lamp) == 0);
	CHECK(supply.Level(Device::hasler, 1) < 1e-6);
	REQUIRE(net.SetEnabled(source, true));
	engine->UpdateBatteryVoltage(1);
	CHECK(net.Current(lamp) > 0);
	supply.SwitchInstruments(false);
	engine->UpdateBatteryVoltage(1);
	CHECK(net.Reading(Bus::control).loadCurrent == 0);
}

TEST_CASE("auxiliaries: LV electric wipers draw motor current, pneumatic wipers draw nothing")
{
	using Supply = physics::LowVoltageSupply;
	using Device = Supply::Device;
	using Bus = physics::LowVoltageBus;
	test::vehicle engine{test::definition::fiz("4e_v1/4e")};
	auto &supply{engine->lowVoltage};
	auto &net{supply.Circuit()};
	auto const source{net.AddSource(Bus::control, 100, 0.1).value()};
	auto const motor{net.AddMotor(Bus::control, {100, 5, 0.5, 0.004, 0.5}).value()};
	CHECK_FALSE(supply.Wire(Device::hasler, motor));
	REQUIRE(supply.Wire(Device::wipers, motor));
	engine->CabActive = 1;
	auto &wipers{engine->wipers};
	wipers.Fit(1);
	wipers.config.positions = 2;
	wipers.config.defaultPosition = 0;
	wipers.config.drive = physics::WiperDrive::electric;
	wipers.config.schemes[0] = {0, 1, 0, 0};
	wipers.config.schemes[1] = {1, 1, 0, 0};
	wipers.SetToDefault();
	REQUIRE(wipers.StepSelector(1));
	engine->UpdateBatteryVoltage(1);
	CHECK(net.Current(motor) > 0);
	wipers.Update(engine->WiperSupplyNow(), 0.1);
	auto const initial{wipers.Position(0)};
	CHECK(initial > 0.09);
	REQUIRE(net.SetSource(source, 50, 0.1));
	engine->UpdateBatteryVoltage(1);
	wipers.Update(engine->WiperSupplyNow(), 0.1);
	CHECK(wipers.Position(0) - initial < initial * 0.55);
	REQUIRE(wipers.StepSelector(-1));
	engine->UpdateBatteryVoltage(0.1);
	CHECK(net.Current(motor) > 0);
	wipers.Update(engine->WiperSupplyNow(), 1);
	CHECK(wipers.Position(0) == 0);
	engine->UpdateBatteryVoltage(0.1);
	CHECK(net.Current(motor) == 0);
	wipers.config.drive = physics::WiperDrive::pneumatic;
	REQUIRE(wipers.StepSelector(1));
	engine->UpdateBatteryVoltage(0.1);
	CHECK(net.Current(motor) == 0);
}

TEST_CASE("LV fleet: EN57 vehicles solve their train wires once per tick in either order")
{
	using Bus = physics::LowVoltageBus;
	test::consist train;
	auto &first{train.add(test::definition::fiz("en57_v1/5bgb"), 1).physics()};
	auto &middle{train.add(test::definition::fiz("en57_v1/6ba_840")).physics()};
	auto &last{train.add(test::definition::fiz("en57_v1/5bgaiii_led_spot")).physics()};
	for (auto *car : {&first, &middle, &last})
	{
		car->lowVoltage.config.controlJumperOhms = 0.05;
		car->lowVoltage.config.converterJumperOhms = 0.05;
		for (auto const side : VehicleEnds)
		{
			car->Couplers[side].PowerFlag = Coupling::power24v | Coupling::power110v;
			car->Couplers[side].PowerCoupling = Coupling::permanent;
		}
	}
	auto &source{first.lowVoltage.Circuit()};
	REQUIRE(source.AddSource(Bus::control, 100, 0.1));
	REQUIRE(source.AddLoad(Bus::converter, 9.7));
	REQUIRE(middle.lowVoltage.Circuit().Empty()); // through-wired, no local equipment
	REQUIRE(last.lowVoltage.Circuit().AddLoad(Bus::control, 9.7));
	REQUIRE(last.lowVoltage.Circuit().AddSource(Bus::converter, 110, 0.1));
	train.step();
	CHECK(last.lowVoltage.Voltage24v() == doctest::Approx(97));
	CHECK(middle.lowVoltage.Meters().valid);
	CHECK(first.lowVoltage.Meters().converterVoltage == doctest::Approx(106.7));
	CHECK(first.Couplers[VehicleEnd::rear].power_24v.current == doctest::Approx(10));
	CHECK(middle.Couplers[VehicleEnd::front].power_24v.current == doctest::Approx(-10));
	CHECK(middle.Couplers[VehicleEnd::rear].power_110v.current == doctest::Approx(-11));
	CHECK(source.LastBalance().sourceJ == doctest::Approx(9.9));
	last.UpdateBatteryVoltage(0.02);
	middle.UpdateBatteryVoltage(0.02);
	CHECK(source.LastBalance().sourceJ == doctest::Approx(9.9));
	first.UpdateBatteryVoltage(0.02);
	CHECK(source.LastBalance().sourceJ == doctest::Approx(19.8));
	CHECK(last.lowVoltage.Voltage24v() == doctest::Approx(97));
	last.Couplers[VehicleEnd::front].PowerFlag = Coupling::power110v;
	train.step();
	CHECK(last.lowVoltage.Voltage24v() == 0);
	CHECK(middle.Couplers[VehicleEnd::rear].power_24v.current == 0);
	CHECK(first.lowVoltage.Meters().converterVoltage == doctest::Approx(106.7));
}

TEST_CASE("LV fleet: the static converter bills the line for efficiency losses and stops on a dead section")
{
	using Bus = physics::LowVoltageBus;
	test::vehicle engine{test::definition::fiz("4e_v1/4e").set("Cntrl", "ConverterStart", "Manual")};
	auto &cab{engine.physics()};
	auto &net{cab.lowVoltage.Circuit()};
	REQUIRE(net.AddSupply(Bus::converter, {physics::LowVoltageCircuit::DriveType::staticConverter, 110, 0.1, 40, 0.9, 1500, 2000}));
	REQUIRE(net.AddSource(Bus::control, 100, 0.1));
	REQUIRE(net.AddLoad(Bus::converter, 10.9));
	cab.pantographCircuit.SetSupplyVoltage(3000);
	cab.lineBreaker.Close();
	cab.ConverterSwitch(true, range_t::local);
	cab.ConverterCheck(0.01);
	auto const initial{cab.CatenaryCurrent()};
	cab.UpdateBatteryVoltage(0.01);
	CHECK(cab.CatenaryCurrent() - initial == doctest::Approx(1090.0 / (0.9 * 3000)));
	cab.pantographCircuit.SetSupplyVoltage(0);
	cab.UpdateBatteryVoltage(0.01);
	CHECK(net.LastBalance().lineInputJ == 0);
	CHECK_FALSE(cab.lowVoltage.Is110vAvailable());
}
