#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "vehicle.h"
#include "logcapture.h"
#include "simulation/simulationsnapshot.h"
#include <cmath>

#include <algorithm>
#include <array>
#include <string>
#include <string_view>

namespace
{
// The mechanical and brake sections come from the test wagon. The electrical data describe
// the four EPA42 connections with artificial cell parameters, not a calibrated TS8u.
test::definition batteryVehicle()
{
	auto definition{test::definition::load("wagon")};
	definition.set("Param", "PWR", 340).set("Wheels", "Axle", "Bo'2'").set("Cntrl", "SCIM", 1).set("Cntrl", "MCPN", 4);
	definition.set("Engine", "EngineType", "ElectricSeriesMotor").set("Engine", "WindingRes", 0.1953);
	definition.set("MotorParamTable0", "rows", {{0, 20, 157, 0, 130, 159, 0}, {1, 22, 289, 0, 141, 294, 0}});
	definition.set("Power", "EnginePower", "Accumulator").set("Power", "Cap", 760).set("Power", "AccuModel", "LeadAcid")
	    .set("Power", "AccuSections", 4).set("Power", "CellsPerSection", 90).set("Power", "AccuInitialSOC", 0.75)
	    .set("Power", "AccuR0", 0.0002).set("Power", "AccuRp", 0.0001).set("Power", "AccuTau", 20)
	    .set("Power", "AccuMinV", 1.5).set("Power", "AccuResetV", 1.8).set("Power", "AccuMaxV", 2.5)
	    .set("Power", "AccuContinuousI", 800).set("Power", "AccuPeakI", 1200).set("Power", "AccuOverloadTime", 5)
	    .set("Power", "AccuMinSOC", 0.1).set("Power", "AccuResetSOC", 0.2).set("Power", "AccuMaxSOC", 1)
	    .set("Power", "AccuChargeI", 150).set("Power", "AccuChargeEfficiency", 0.9).set("Power", "AccuTemperature", 12);
	definition.set("AccuOCV", "rows", {{0, 1.9}, {0.5, 2.0}, {1, 2.1}});
	definition.set("RList", "Size", 4).set("RList", "rows", {
	    {0, 0, 0, 0, 0, 0, 1}, {1, 0, 1, 2, 0, 0, 1}, {2, 0.12, 1, 2, 1, 0, 2},
	    {3, 0, 1, 2, 0, 0, 4}, {4, 0, 2, 1, 0, 1, 4}});
	return definition;
}

void rejects(std::string const &text, std::string_view const diagnostic)
{
	test::log_capture const log;
	physics::Vehicle engine(0.0, "test", "test", 0);
	CHECK_FALSE(engine.LoadFIZ_Text(text));
	CHECK(engine.TractionPack() == nullptr);
	CHECK(std::ranges::any_of(log.lines(), [diagnostic](std::string_view line) { return line.find(diagnostic) != std::string_view::npos; }));
}

std::string powerLast()
{
	auto text{batteryVehicle().text()};
	auto const start{text.find("Power:")};
	auto const length{text.find('\n', start) + 1 - start};
	auto const power{text.substr(start, length)};
	text.erase(start, length);
	return text + power;
}
} // namespace

TEST_CASE("fiz traction battery: the EPA42 file selects the four circuits and three stages of field weakening")
{
	test::vehicle engine{test::definition::source("docs/epa42_v1/epa42-test.fiz")};
	auto const *pack{engine->TractionPack()};
	REQUIRE(pack != nullptr);
	REQUIRE(pack->SectionCount() == 4);
	CHECK(engine->NPoweredAxles() == 2);
	CHECK(engine->NAxles() == 4);
	CHECK(engine->RlistSize == 14);
	CHECK(engine->RList[0].Bn == 0);
	CHECK(engine->RList[0].Mn == 0);
	std::array const series{1, 1, 2, 2, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4};
	for (std::size_t i = 0; i < series.size(); ++i)
	{
		CAPTURE(i);
		auto const &row{engine->RList[i]};
		CHECK(row.sectionsInSeries == series[i]);
		CHECK(row.ScndAct == std::max(0, static_cast<int>(i) - 11));
		if (i == 0)
			continue;
		CHECK(row.Bn == (i < 8 ? 1 : 2));
		CHECK(row.Bn * row.Mn == 2);
		physics::StoragePort::Source source;
		REQUIRE(pack->Describe({physics::StoragePort::Mode::traction, row.sectionsInSeries}, source));
		CHECK(source.noLoadVoltage == doctest::Approx(series[i] * 180));
		physics::StoragePort::Result trial;
		REQUIRE(pack->Evaluate({{physics::StoragePort::Mode::traction, row.sectionsInSeries}, 300.0 * row.Bn, 0.01}, trial));
		CHECK(trial.trip == physics::StoragePort::Trip::none);
		auto const amps{300.0 * row.Bn * series[i] / 4};
		CHECK(trial.point.voltage == doctest::Approx(series[i] * (180 - 0.02 * amps)));
		for (auto const &section : trial.point.sections)
			CHECK(section.current == doctest::Approx(amps));
	}
	CHECK(pack->StateOfCharge() == 1);
}

TEST_CASE("fiz traction battery: setup keeps one state per physical section and reads the whole RList")
{
	test::vehicle engine{batteryVehicle()};
	auto const *pack{engine->TractionPack()};
	REQUIRE(pack != nullptr);
	REQUIRE(pack->SectionCount() == 4);
	CHECK(pack->config.cellsPerSection == 90);
	CHECK(pack->config.capacityAh == 760);
	CHECK(pack->config.chargeCurrent == 150);
	CHECK(pack->config.chargeEfficiency == doctest::Approx(0.9));
	CHECK(pack->config.timeConstant == 20);
	for (int index = 0; index < 4; ++index)
	{
		CHECK(pack->Section(index).chargeAh == doctest::Approx(570));
		CHECK(pack->Section(index).temperatureC == 12);
	}
	CHECK(engine->RList[2].R == doctest::Approx(0.12));
	CHECK(engine->RList[2].AutoSwitch);
	CHECK(engine->RList[4].ScndAct == 1);
	std::array const series{1, 1, 2, 4, 4};
	for (std::size_t i = 0; i < series.size(); ++i)
	{
		auto const ns{engine->RList[i].sectionsInSeries};
		CHECK(ns == series[i]);
		physics::StoragePort::Source source;
		REQUIRE(pack->Describe({physics::StoragePort::Mode::traction, ns}, source));
		CHECK(source.noLoadVoltage == doctest::Approx(90 * 2.05 * ns));
	}
}

TEST_CASE("fiz traction battery: the initial reserve and optional defaults apply to the whole set")
{
	auto definition{batteryVehicle()};
	for (auto const *key : {"AccuMinSOC", "AccuMaxSOC", "AccuTemperature", "AccuChargeI", "AccuChargeEfficiency"})
		definition.remove("Power", key);
	test::vehicle engine{definition.set("Power", "AccuInitialSOC", 0)};
	auto const *pack{engine->TractionPack()};
	REQUIRE(pack != nullptr);
	CHECK(pack->config.minSoc == 0);
	CHECK(pack->config.maxSoc == 1);
	CHECK(pack->config.chargeCurrent == 0);
	CHECK(pack->config.chargeEfficiency == 1);
	CHECK(pack->Section(3).temperatureC == 20);
	CHECK_FALSE(pack->CanSupply({physics::StoragePort::Mode::traction, 1}));
}

TEST_CASE("fiz traction battery: section count, independent of motor count, determines the allowed series lengths")
{
	auto definition{batteryVehicle()};
	definition.set("RList", "Size", 1).set("RList", "rows", {{0, 0, 0, 0, 0, 0, 1}, {1, 0, 1, 2, 0, 0, 3}});
	rejects(definition.text(), "Ns");
	test::vehicle engine{definition.set("Power", "AccuSections", 6).set("Power", "EnginePower", "Accu")};
	REQUIRE(engine->TractionPack() != nullptr);
	CHECK(engine->TractionPack()->SectionCount() == 6);
	CHECK(engine->RList[1].sectionsInSeries == 3);
}

TEST_CASE("fiz traction battery: invalid definitions fail to load instead of using the low voltage supply")
{
	for (auto const *value : {"0", "-1", "4.5", "4x", "65536", "999999999999999999999"})
	{
		CAPTURE(value);
		rejects(batteryVehicle().set("Power", "AccuSections", value).text(), "AccuSections");
	}
	rejects(batteryVehicle().set("Power", "AccuModel", "Unknown").text(), "AccuModel");
	rejects(batteryVehicle().set("Power", "EnginePower", "CurrentCollector").text(), "EnginePower");
	rejects(batteryVehicle().remove("Engine").text(), "Engine");
	rejects(batteryVehicle().remove("Wheels").text(), "Wheels");
	rejects(batteryVehicle().set("Power", "CellsPerSection", "90.5").text(), "CellsPerSection");
	rejects(batteryVehicle().set("Power", "AccuR0", "inf").text(), "AccuR0");
	rejects(batteryVehicle().set("Power", "AccuR0", 0).text(), "AccuR0");
	rejects(batteryVehicle().set("Power", "Cap", "760Ah").text(), "Cap");
	rejects(batteryVehicle().remove("Power", "AccuTau").text(), "AccuTau");
	rejects(batteryVehicle().remove("AccuOCV").text(), "AccuOCV");
	rejects(batteryVehicle().set("AccuOCV", "rows", {{0, 1.9}, {0, 2}, {1, 2.1}}).text(), "AccuOCV");
	rejects(batteryVehicle().set("AccuOCV", "rows", {{0, 1.9}, {1, "bad"}}).text(), "AccuOCV");
	rejects(batteryVehicle().set("AccuOCV", "rows", {{0, 2.1}, {1, 2.0}}).text(), "AccuOCV");
	rejects(batteryVehicle().set("AccuOCV", "rows", {{0.01, 1.9}, {1, 2.0}}).text(), "AccuOCV");
	rejects(batteryVehicle().set("RList", "Size", 5).text(), "RList");
	rejects(batteryVehicle().set("Power", "AccuInitialSOC", 1.1).text(), "AccuInitialSOC");
	rejects(batteryVehicle().set("Power", "AccuPeakI", 1).text(), "AccuPeakI");
	rejects(batteryVehicle().set("Power", "AccuResetV", 1.1).text(), "AccuResetV");
	rejects(batteryVehicle().set("Power", "AccuChargeEfficiency", 1.01).text(), "AccuChargeEfficiency");
	rejects(batteryVehicle().set("Power", "AccuResetSOC", 0.05).text(), "AccuResetSOC");
}

TEST_CASE("fiz traction battery: incomplete or stale tables do not survive a second load")
{
	physics::Vehicle engine(0.0, "test", "test", 0);
	auto const text{batteryVehicle().text()};
	REQUIRE(engine.LoadFIZ_Text(text));
	REQUIRE(engine.TractionPack() != nullptr);
	CHECK_FALSE(engine.LoadFIZ_Text(batteryVehicle().remove("MotorParamTable0").text()));
	CHECK(engine.TractionPack() == nullptr);
	REQUIRE(engine.LoadFIZ_Text(text));
	CHECK_FALSE(engine.LoadFIZ_Text(batteryVehicle().set("MotorParamTable0", "rows", {{0, 20, 157, 0, 130, 159, 0}}).text()));
	CHECK(engine.TractionPack() == nullptr);
	REQUIRE(engine.LoadFIZ_Text(text));
	REQUIRE(engine.LoadFIZ_Text(test::definition::load("wagon").text()));
	CHECK(engine.TractionPack() == nullptr);
	auto missingEnd{text};
	missingEnd.erase(missingEnd.find("END-OCV"), 7);
	rejects(missingEnd, "AccuOCV");
	auto const end{text.find("END-RL")};
	rejects(text.substr(0, end), "RList");
}

TEST_CASE("fiz traction battery: a bad later row is reported even if Power follows RList")
{
	auto late{powerLast()};
	late[late.find(" AccuModel=")] = '\t';
	physics::Vehicle engine(0.0, "test", "test", 0);
	REQUIRE(engine.LoadFIZ_Text(late));
	REQUIRE(engine.TractionPack() != nullptr);
	CHECK(engine.TractionPack()->SectionCount() == 4);
	rejects(late + "Power: EnginePower=Accumulator Cap=50\n", "AccuModel");
	late.erase(late.find("END-OCV"), 7);
	rejects(late, "AccuOCV");
	for (auto const *row : {"2 0 1 2", "2 0 1 2 0 0", "2 0 1 2 0 0 2.5", "2 bad 1 2 0 0 2", "2 -1 1 2 0 0 2",
	                        "2 0 2 2 0 0 2", "2 0 1 2 0 7 2", "2 0 1 2 0 -1 2", "2 0 1 2 0 0 2 extra", "2 0 1 2 3 0 2"})
	{
		CAPTURE(row);
		auto text{powerLast()};
		auto const position{text.find("2 0.12")};
		REQUIRE(position != std::string::npos);
		text.replace(position, text.find('\n', position) - position, row);
		rejects(text, "RList row 3");
	}
}

TEST_CASE("fiz traction battery: old sources and five or six column lists still load without a traction pack")
{
	for (auto const *source : {"Accumulator", "Accu", "CurrentCollector"})
	{
		auto definition{batteryVehicle()};
		definition.remove("Power").remove("AccuOCV").set("Power", "EnginePower", source)
		    .set("Power", "SystemPower", "Accumulator").set("Power", "Cap", 125).set("Power", "RS", "Main");
		definition.set("RList", "Size", 2).set("RList", "rows", {{0, 0, 0, 0, 0}, {1, 0, 1, 2, 0}, {2, 0, 2, 1, 0, 1}});
		test::vehicle engine{definition};
		CHECK(engine->TractionPack() == nullptr);
		CHECK(engine->RList[1].ScndAct == 0);
		CHECK(engine->RList[2].ScndAct == 1);
		CHECK(engine->RList[2].sectionsInSeries == 0);
		if (engine->EnginePowerSource.SourceType == TPowerSource::Accumulator)
		{
			CHECK(engine->EnginePowerSource.RAccumulator.MaxCapacity == 125);
			CHECK(engine->EnginePowerSource.RAccumulator.RechargeSource == TPowerSource::Main);
		}
	}
}

namespace
{
using Mode = physics::StoragePort::Mode;

test::definition epa42()
{
	return test::definition::source("docs/epa42_v1/epa42-test.fiz");
}

void closeBreaker(test::vehicle &engine)
{
	engine->BatterySwitch(true, range_t::local);
	engine->CabActivisation();
	engine.run(0.5);
	REQUIRE(engine->MainSwitch(true, range_t::local));
	REQUIRE(engine->lineBreaker.IsClosed());
}
} // namespace

TEST_CASE("battery supply: starting EPA42 at zero on unelectrified track, without an artificial pantograph voltage")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	REQUIRE(engine->TractionPack() != nullptr);
	CHECK(engine->EnginePowerSource.MaxVoltage == 720);
	CHECK(engine->TractionBatteryConnection().mode == Mode::traction);
	CHECK(engine->TractionBatteryConnection().sectionsInSeries == 1);
	CHECK(engine->EnginePowerSourceVoltage() == doctest::Approx(180));
	CHECK(engine->MainCircuitVoltage() == 0);
	CHECK(engine->TractionMotorVoltage() == 0);
	engine->BatterySwitch(false, range_t::local);
	engine.run(0.2);
	CHECK_FALSE(engine->lowVoltage.IsAvailable());
	CHECK_FALSE(engine->MainSwitchCheck());
	CHECK_FALSE(engine->lineBreaker.IsInitialised());
	engine->BatterySwitch(true, range_t::local);
	engine->CabActivisation();
	engine.run(0.05);
	CHECK_FALSE(engine->MainSwitchCheck());
	engine.run(0.5);
	REQUIRE(engine->lowVoltage.IsAvailable());
	CHECK(engine->lowVoltage.config.nominalBatteryVoltage == 110);
	CHECK(engine->lowVoltage.BatteryVoltage() <= 110);
	CHECK(engine->MainCtrlActualPos == 0);
	CHECK(engine->EnginePowerSourceVoltage() == doctest::Approx(180));
	CHECK(engine->MainCircuitVoltage() == 0);
	CHECK(engine->TractionSupplyMinVoltage() == doctest::Approx(135));
	REQUIRE(engine->MainSwitch(true, range_t::local));
	engine.run(0.2);
	CHECK(engine->lineBreaker.IsClosed());
	CHECK(engine->MainCircuitPowered());
	CHECK(engine->MainCircuitVoltage() == doctest::Approx(180));
	CHECK(engine->EngineVoltage == 0);
	CHECK(engine->TractionMotorVoltage() == 0);
	CHECK_FALSE(engine->lineContactors.IsClosed());
	CHECK(engine->Im == 0);
	CHECK(engine->Itot == 0);
	CHECK(engine->Ft() == 0);
	CHECK(engine->pantographCircuit.SupplyVoltage() == 0);
	CHECK(engine->CatenaryCurrent() == 0);
	CHECK(engine->TractionPack()->StateOfCharge() == 1);
	// The automatic converter of the 6D keeps control power after the battery switch opens.
	engine->BatterySwitch(false, range_t::local);
	engine.run(0.2);
	CHECK_FALSE(engine->lowVoltage.IsBatteryOn());
	CHECK(engine->converter.IsRunning());
	CHECK(engine->lowVoltage.Is110vAvailable());
	CHECK(engine->lineBreaker.IsClosed());
	engine->lowVoltage.SetSupply(0, false);
	engine->VoltageRelaysCheck();
	CHECK_FALSE(engine->lineBreaker.IsClosed());
	CHECK_FALSE(engine->MainCircuitPowered());
	CHECK(engine->MainCircuitVoltage() == 0);
	CHECK(engine->EnginePowerSourceVoltage() == doctest::Approx(180));
}

TEST_CASE("battery supply: the actual camshaft selects the voltage, the reverser its sign and the contactors the motor")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	closeBreaker(engine);
	REQUIRE(engine->DirectionForward());
	engine.run(0.1);
	CHECK(engine->EngineVoltage == doctest::Approx(180));
	CHECK(engine->TractionMotorVoltage() == 0);
	REQUIRE(engine->DirectionBackward());
	REQUIRE(engine->DirectionBackward());
	engine.run(0.1);
	CHECK(engine->EngineVoltage == doctest::Approx(-180));
	CHECK(engine->MainCircuitVoltage() == doctest::Approx(180));
	CHECK(engine->TractionMotorVoltage() == 0);
	engine->SetMainCtrlPos(11);
	CHECK(engine->EnginePowerSourceVoltage() == doctest::Approx(180));

	struct Position
	{
		int index;
		double supply;
		double motor;
	};
	for (auto const row : {Position{1, 180, 90}, Position{3, 360, 180}, Position{7, 720, 360},
	                       Position{11, 720, 720}, Position{2, 360, 162}, Position{1, 180, 90}})
	{
		CAPTURE(row.index);
		engine->MainCtrlActualPos = row.index;
		engine->lineContactors.Open();
		engine->VoltageRelaysCheck();
		CHECK(engine->EnginePowerSourceVoltage() == doctest::Approx(row.supply));
		CHECK(engine->MainCircuitVoltage() == doctest::Approx(row.supply));
		CHECK(engine->TractionMotorVoltage() == 0);
		CHECK(engine->TractionSupplyMinVoltage() == doctest::Approx(0.75 * row.supply));
		engine->lineContactors.Close();
		engine->Im = -300;
		CHECK(engine->TractionMotorVoltage() == doctest::Approx(row.motor));
	}
	CHECK(engine->TractionPack()->StateOfCharge() == 1);
	CHECK(engine->TractionPack()->Section(3).chargeAh == 760);
	REQUIRE(engine->MainSwitch(false, range_t::local));
	CHECK(engine->MainCircuitVoltage() == 0);
	CHECK(engine->TractionMotorVoltage() == 0);
	CHECK(engine->Im == 0);
	CHECK_FALSE(engine->lineContactors.IsClosed());
}

TEST_CASE("battery supply: isolation and charging open the breaker and disconnect the motors immediately")
{
	for (auto const mode : {Mode::isolated, Mode::charging})
	{
		test::vehicle engine{epa42(), 0.0, "test", 1};
		closeBreaker(engine);
		engine->MainCtrlActualPos = 3;
		engine->lineContactors.Close();
		engine->Im = 100;
		engine->Itot = 100;
		REQUIRE(engine->SetTractionBatteryMode(mode));
		CHECK_FALSE(engine->SetTractionBatteryMode(mode));
		CHECK(engine->TractionBatteryConnection().mode == mode);
		CHECK(engine->TractionBatteryConnection().sectionsInSeries == (mode == Mode::charging ? 4 : 0));
		CHECK_FALSE(engine->lineBreaker.IsClosed());
		CHECK_FALSE(engine->lineContactors.IsClosed());
		CHECK_FALSE(engine->MainCircuitPowered());
		CHECK(engine->Im == 0);
		CHECK(engine->Itot == 0);
		CHECK(engine->EnginePowerSourceVoltage() == 0);
		CHECK(engine->MainCircuitVoltage() == 0);
		CHECK(engine->TractionMotorVoltage() == 0);
		engine.run(0.5);
		CHECK_FALSE(engine->MainSwitch(true, range_t::local));
		REQUIRE(engine->SetTractionBatteryMode(Mode::traction));
		CHECK_FALSE(engine->MainSwitchCheck());
		engine.run(0.5);
		CHECK(engine->MainCtrlActualPos == 0);
		CHECK_FALSE(engine->lineBreaker.IsClosed());
		CHECK(engine->MainSwitch(true, range_t::local));
		CHECK(engine->TractionPack()->StateOfCharge() == 1);
	}
}

TEST_CASE("battery supply: a live high voltage coupling cannot energise or replace the pack")
{
	test::consist train;
	auto &first{train.add(test::definition::load("wagon").set("BuffCoupl", "AllowedFlag", 47)).physics()};
	auto &engine{train.add(batteryVehicle().set("BuffCoupl", "AllowedFlag", 47)).physics()};
	train.add(test::definition::load("wagon").set("BuffCoupl", "AllowedFlag", 47));
	auto &line{first.Couplers[VehicleEnd::rear].power_high};
	line.is_live = true;
	line.voltage = 3000;
	REQUIRE(engine.GetTrainsetHighVoltage() == 3000);
	engine.pantographCircuit.SetSupplyVoltage(3100);
	engine.lowVoltage.SetSupply(24, false);
	engine.LastSwitchingTime = 1;
	engine.MainsCheck(0.1);
	CHECK(engine.TractionSupplyVoltage() == doctest::Approx(184.5));
	CHECK(engine.EnginePowerSourceVoltage() == doctest::Approx(184.5));
	REQUIRE(engine.MainSwitch(true, range_t::local));
	engine.Itot = 300;
	engine.TotalCurrent = 8;
	CHECK(engine.CatenaryCurrent() == 0);
	CHECK(engine.LocalPowerVoltage(Coupling::highVoltage) == 0);
	// The through cable still carries its own loads. No part of the 300 A of traction goes on it.
	engine.PowerCouplersCheck(0.01, Coupling::highVoltage);
	auto const &cable{engine.Couplers[VehicleEnd::rear].power_high};
	REQUIRE(cable.is_live);
	CHECK(cable.voltage == 3000);
	CHECK(cable.current == doctest::Approx(8));
	REQUIRE(engine.SetTractionBatteryMode(Mode::isolated));
	engine.MainsCheck(0.5);
	CHECK(engine.GetTrainsetHighVoltage() == 3000);
	CHECK(engine.EnginePowerSourceVoltage() == 0);
	CHECK(engine.TractionSupplyVoltage() == 0);
	CHECK_FALSE(engine.MainSwitchCheck());
}

TEST_CASE("battery supply: the breaker and line contactors keep their own interlocks")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	engine->BatterySwitch(true, range_t::local);
	engine->CabActivisation();
	engine.run(0.5);
	REQUIRE(engine->MainSwitchCheck());
	engine->MainCtrlActualPos = 3;
	CHECK_FALSE(engine->MainSwitchCheck());
	engine->MainCtrlActualPos = 0;
	engine->protection.UpdateGround(false);
	CHECK_FALSE(engine->MainSwitchCheck());
	engine->LowVoltagePowerCheck(0.01);
	REQUIRE(engine->MainSwitch(true, range_t::local));
	engine->brakes.cylinderPressure = 0;
	engine->brakePipe.SetPressure(5.0);
	CHECK_FALSE(engine->MotorConnectorsCheck());
	REQUIRE(engine->DirectionForward());
	engine->brakePipe.SetPressure(3.0);
	CHECK_FALSE(engine->MotorConnectorsCheck());
	CHECK(engine->protection.PressureSwitchTripped());
	engine->brakePipe.SetPressure(5.0);
	engine->lineContactors.ForceOpen(true);
	CHECK_FALSE(engine->MotorConnectorsCheck());
	engine->lineContactors.ForceOpen(false);
	REQUIRE(engine->MotorConnectorsCheck());
	engine->SetMainCtrlPos(1);
	engine->AutoRelayCheck();
	REQUIRE(engine->lineContactors.IsClosed());
	CHECK(engine->TractionMotorVoltage() == doctest::Approx(90));
	engine->lowVoltage.SetSupply(0, false);
	engine->VoltageRelaysCheck();
	CHECK_FALSE(engine->lineBreaker.IsClosed());
	CHECK_FALSE(engine->lineContactors.IsClosed());
	CHECK(engine->TractionMotorVoltage() == 0);
}

TEST_CASE("battery supply: empty or out-of-range sections inhibit the breaker even with low voltage control")
{
	for (auto const state : {"empty", "low", "high"})
	{
		CAPTURE(state);
		auto definition{batteryVehicle()};
		if (std::string_view{state} == "empty")
			definition.set("Power", "AccuInitialSOC", 0.05);
		else if (std::string_view{state} == "low")
			definition.set("Power", "AccuMinV", 2.06).set("Power", "AccuResetV", 2.08);
		else
			definition.set("Power", "AccuMaxV", 2.01);
		test::vehicle engine{definition};
		engine->lowVoltage.SetSupply(24, true);
		engine->LastSwitchingTime = 1;
		engine->MainsCheck(0.1);
		CHECK_FALSE(engine->MainSwitch(true, range_t::local));
		CHECK_FALSE(engine->MainCircuitPowered());
		CHECK(engine->EnginePowerSourceVoltage() == 0);
		if (std::string_view{state} == "high")
			CHECK_FALSE(engine->protection.OvervoltageHolds());
		else
			CHECK_FALSE(engine->protection.UndervoltageHolds());
	}
}

TEST_CASE("battery supply: legacy accumulators keep their low voltage supply and substitute collector reading")
{
	auto definition{batteryVehicle()};
	definition.remove("Power", "AccuModel").remove("AccuOCV").set("Power", "MaxVoltage", 720);
	test::vehicle engine{definition};
	engine->lowVoltage.SetSupply(24, false);
	CHECK(engine->TractionPack() == nullptr);
	CHECK_FALSE(engine->SetTractionBatteryMode(Mode::traction));
	CHECK(engine->EnginePowerSourceVoltage() == 24);
	CHECK(engine->NonCollectorVoltage() == doctest::Approx(684));
	CHECK_FALSE(engine->MainSwitchCheck());
}

namespace
{
void connectMotors(test::vehicle &engine, int const position, int const direction = 1)
{
	closeBreaker(engine);
	REQUIRE((direction == 1 ? engine->DirectionForward() : engine->DirectionBackward()));
	engine->brakes.cylinderPressure = 0;
	engine->brakePipe.SetPressure(5.0);
	engine->SetMainCtrlPos(position);
	engine->MainCtrlActualPos = position;
	engine->lineContactors.Close();
	REQUIRE(engine->MainCircuitPowered());
}

// Invert the measured full-field back EMF, independently of the quadratic current solver.
double fullFieldSpeed(double const motorVoltage, double const amps)
{
	return (motorVoltage - amps * 0.1953) / (129.5567 * amps / (amps + 158.615));
}
} // namespace

TEST_CASE("battery traction: the four connections draw 300 A per motor in either direction")
{
	struct Point
	{
		int position;
		double packAmps;
		double sectionAmps;
		double voltage;
		double motorVoltage;
	};
	for (auto const &point : {Point{1, 300, 75, 178.5, 89.25}, Point{3, 300, 150, 354, 177},
	                          Point{7, 300, 300, 696, 348}, Point{11, 600, 600, 672, 672}})
	{
		for (int const direction : {1, -1})
		{
			CAPTURE(point.position);
			CAPTURE(direction);
			test::vehicle engine{epa42(), 0.0, "test", 1};
			connectMotors(engine, point.position, direction);
			engine->enrot = direction * fullFieldSpeed(point.motorVoltage, 300);
			engine->SeriesMotorTractionForce(0.01);
			auto const &pack{*engine->TractionPack()};
			REQUIRE(engine->lineBreaker.IsClosed());
			CHECK(pack.TripReason() == physics::StoragePort::Trip::none);
			CHECK(engine->Im == doctest::Approx(direction * 300));
			CHECK(engine->Itot == doctest::Approx(direction * point.packAmps));
			CHECK(pack.Current() == doctest::Approx(point.packAmps));
			CHECK(pack.TerminalVoltage() == doctest::Approx(point.voltage));
			CHECK(engine->EngineVoltage == doctest::Approx(direction * point.voltage));
			CHECK(engine->MainCircuitVoltage() == doctest::Approx(point.voltage));
			CHECK(engine->TractionMotorVoltage() == doctest::Approx(point.motorVoltage));
			CHECK(engine->EnginePower == doctest::Approx(point.voltage * point.packAmps / 1000));
			CHECK(engine->CatenaryCurrent() == 0);
			auto const moment{direction * 20.0237 * 300 * 300 / (300 + 156.957)};
			CHECK(engine->Mm() == doctest::Approx(moment));
			CHECK(engine->Ft() == doctest::Approx(moment * (75.0 / 17) * 2 / 0.55));
			// Hold 300 A as polarization changes the voltage over the ten seconds.
			double energy{point.voltage * point.packAmps * 0.01};
			for (int step = 1; step < 1000; ++step)
			{
				auto const &row{engine->RList[point.position]};
				auto const voltage{point.voltage - row.sectionsInSeries * pack.Section(0).polarizationVoltage};
				engine->enrot = direction * fullFieldSpeed(voltage / row.Mn, 300);
				engine->SeriesMotorTractionForce(0.01);
				energy += voltage * point.packAmps * 0.01;
			}
			CHECK(pack.TakeSnapshot().deliveredKwh == doctest::Approx(energy / 3.6e6));
			for (std::size_t i = 0; i < 4; ++i)
			{
				CHECK(pack.LastPoint().sections[i].current == doctest::Approx(point.sectionAmps));
				CHECK(760 - pack.Section(i).chargeAh == doctest::Approx(point.sectionAmps * 10 / 3600));
			}
		}
	}
}

TEST_CASE("battery traction: a weaker parallel string drops out at light load without any trial discharge")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	connectMotors(engine, 3);
	auto pack{*engine->TractionPack()};
	auto snapshot{pack.TakeSnapshot()};
	snapshot.sections[2].polarizationVoltage = 4;
	snapshot.sections[3].polarizationVoltage = 4;
	REQUIRE(pack.RestoreSnapshot(snapshot));
	auto const connection{engine->TractionBatteryConnection()};
	physics::StoragePort::Source source;
	REQUIRE(pack.Describe(connection, source));
	REQUIRE(source.segments.size() == 2);
	// 360 V and 352 V, each through 0.04 ohm. The weaker string joins at 200 A.
	for (int const amps : {100, 200, 300})
	{
		CAPTURE(amps);
		auto const voltage{amps <= 200 ? 360 - 0.04 * amps : 356 - 0.02 * amps};
		engine->enrot = fullFieldSpeed(voltage / 2, amps);
		auto const motor{engine->BatteryMotorCurrent(source)};
		REQUIRE(motor.has_value());
		CHECK(*motor == doctest::Approx(amps));
		physics::StoragePort::Result trial;
		REQUIRE(pack.Evaluate({connection, *motor, 1}, trial));
		CHECK(trial.point.voltage == doctest::Approx(voltage));
		CHECK(trial.point.sections[0].current == doctest::Approx(std::min(amps, 250)));
		CHECK(trial.point.sections[2].current == doctest::Approx(std::max(0, amps - 250)));
		CHECK(engine->Im == 0);
		CHECK(engine->Itot == 0);
		CHECK(engine->EnginePower == 0);
		CHECK(pack.Section(0).chargeAh == 760);
		CHECK(engine->TractionPack()->Section(0).chargeAh == 760);
	}
}

TEST_CASE("battery traction: starting and circuit resistances are upstream of both motors")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	connectMotors(engine, 2);
	engine->CircuitRes = 0.02;
	engine->SetMainCtrlPos(11);
	engine->enrot = fullFieldSpeed(156, 300);
	engine->SeriesMotorTractionForce(0.01);
	CHECK(engine->Im == doctest::Approx(300));
	CHECK(engine->ResistorsFlag);
	CHECK(engine->MainCircuitVoltage() == doctest::Approx(354));
	CHECK(engine->TractionMotorVoltage() == doctest::Approx(156));
	engine->MainCtrlActualPos = 7;
	CHECK(engine->MainCircuitVoltage() == doctest::Approx(4 * (180 - engine->TractionPack()->Section(0).polarizationVoltage)));
}

TEST_CASE("battery traction: all three field steps use the camshaft for back EMF and torque")
{
	struct Field
	{
		int position;
		double flux;
		double saturation;
		double torque;
		double torqueSaturation;
	};
	for (auto const field : {Field{12, 140.8378, 293.822, 21.8211, 288.732}, Field{13, 171.7368, 664.152, 26.79, 653.025},
	                         Field{14, 261.279, 1737.335, 41.5797, 1737.335}})
	{
		CAPTURE(field.position);
		test::vehicle engine{epa42(), 0.0, "test", 1};
		connectMotors(engine, field.position);
		engine->enrot = (672 - 300 * 0.1953) / (field.flux * 300 / (300 + field.saturation));
		engine->SeriesMotorTractionForce(0.01);
		CHECK(engine->Im == doctest::Approx(300));
		CHECK(engine->Mm() == doctest::Approx(field.torque * 300 * 300 / (300 + field.torqueSaturation)));
	}
}

TEST_CASE("battery traction: an immediate section overcurrent opens the breaker without delivering an impulse")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	connectMotors(engine, 11);
	engine->enrot = 0;
	engine->SeriesMotorTractionForce(0.1);
	CHECK(engine->TractionPack()->TripReason() == physics::StoragePort::Trip::overcurrent);
	CHECK_FALSE(engine->lineBreaker.IsClosed());
	CHECK_FALSE(engine->lineContactors.IsClosed());
	CHECK(engine->TractionPack()->Section(0).chargeAh == 760);
	CHECK(engine->TractionPack()->Current() == 0);
	CHECK(engine->Im == 0);
	CHECK(engine->EnginePower == 0);
	CHECK(engine->Ft() == 0);
}

TEST_CASE("battery traction: the normal force step starts off wire and the next step sees polarization")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	closeBreaker(engine);
	REQUIRE(engine->DirectionForward());
	engine->brakes.cylinderPressure = 0;
	engine->brakePipe.SetPressure(5.0);
	engine->SetMainCtrlPos(1);
	engine->AutoRelayCheck();
	REQUIRE(engine->lineContactors.IsClosed());
	REQUIRE(engine->MainCtrlActualPos == 1);
	engine.step();
	auto const &pack{*engine->TractionPack()};
	auto const amps{180 / (2 * 0.1953 + 0.02 / 4)};
	REQUIRE(engine->Im == doctest::Approx(amps));
	CHECK(engine->Ft() > 0);
	CHECK(engine->EnginePower == doctest::Approx((180 - 0.005 * amps) * amps / 1000));
	CHECK(760 - pack.Section(0).chargeAh == doctest::Approx(amps * 0.01 / (4 * 3600)).epsilon(1e-9));
	auto const drop{pack.Section(0).polarizationVoltage};
	REQUIRE(drop > 0);
	engine->enrot = 0;
	engine->SeriesMotorTractionForce(0.01);
	CHECK(engine->Im == doctest::Approx((180 - drop) / (2 * 0.1953 + 0.005)).epsilon(1e-9));
	auto const remaining{pack.Section(0).chargeAh};
	engine->lineContactors.Open();
	engine->SeriesMotorTractionForce(0.01);
	CHECK(pack.Section(0).chargeAh == remaining);
	CHECK(pack.Current() == 0);
	CHECK(engine->Im == 0);
	CHECK(engine->Itot == 0);
	CHECK(engine->EnginePower == 0);
	CHECK(engine->Ft() == 0);
}

TEST_CASE("battery traction: rejecting a trial and pausing leave the last accepted reading intact")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	connectMotors(engine, 1);
	engine->enrot = fullFieldSpeed(89.25, 300);
	engine->SeriesMotorTractionForce(0.01);
	auto const &pack{*engine->TractionPack()};
	auto const remaining{pack.Section(0).chargeAh};
	auto const drop{pack.Section(0).polarizationVoltage};
	physics::StoragePort::Source source;
	REQUIRE(pack.Describe(engine->TractionBatteryConnection(), source));
	source.segments.front().lowerVoltage = 179;
	CHECK_FALSE(engine->BatteryMotorCurrent(source).has_value());
	engine->SeriesMotorTractionForce(0);
	CHECK(pack.Section(0).chargeAh == remaining);
	CHECK(pack.Section(0).polarizationVoltage == drop);
	CHECK(pack.TripReason() == physics::StoragePort::Trip::none);
	CHECK(engine->Im == doctest::Approx(300));
	CHECK(engine->MainCircuitVoltage() == doctest::Approx(178.5));
	CHECK(engine->lineBreaker.IsClosed());
}

namespace
{
namespace snap = simulation::snapshot;
using Trip = physics::StoragePort::Trip;

snap::record savedBattery(test::vehicle &engine)
{
	snap::document file;
	file.add("snapshot", "1");
	engine->SnapshotSave(file.add("vehicle", "test"));
	auto const parsed{snap::parse(snap::to_text(file))};
	REQUIRE(parsed.problems.empty());
	REQUIRE(parsed.records.size() == 2);
	return parsed.records.back();
}

// A flat OCV and no polarization hold the branch current constant at a fixed speed.
test::definition constantCurrentVehicle()
{
	auto definition{batteryVehicle()};
	definition.set("Cntrl", "GroundRelayStart", "Automatic").set("Cntrl", "MainStart", "Manual")
	    .set("Cntrl", "MainInitTime", 0.1).set("Cntrl", "Camshaft", "Yes");
	definition.set("Light", "LMaxVoltage", 24).set("Engine", "nmax", 3000);
	definition.set("Circuit", "ImaxLo", 540).set("Circuit", "ImaxHi", 540);
	definition.set("Power", "AccuRp", 0).set("Power", "AccuMinSOC", 0).set("Power", "MaxVoltage", 720);
	definition.set("AccuOCV", "rows", {{0, 2}, {1, 2}});
	return definition;
}

void setSeriesCurrent(test::vehicle &engine, double const amps)
{
	engine->enrot = ((720 - 0.072 * amps) / 2 - 0.1953 * amps) / (130 * amps / (amps + 159));
}
} // namespace

TEST_CASE("battery traction: the weakest of four series sections supplies only half a second at 360 A")
{
	for (int const steps : {1, 10, 100})
	{
		CAPTURE(steps);
		test::vehicle engine{constantCurrentVehicle(), 0.0, "test", 1};
		connectMotors(engine, 3);
		setSeriesCurrent(engine, 360);
		auto initial{savedBattery(engine)};
		auto sections{snap::text_numbers(initial.text("packsections"))};
		REQUIRE(sections.size() == 28);
		sections[14] = 0.05; // the third section
		initial.set("packsections", snap::numbers_text(sections));
		engine->SnapshotLoad(initial);
		auto const &pack{*engine->TractionPack()};
		REQUIRE(pack.Section(2).chargeAh == 0.05);
		double impulse{};
		double forceImpulse{};
		for (int i = 0; i < steps; ++i)
		{
			engine->SeriesMotorTractionForce(1.0 / steps);
			impulse += engine->Mm() / steps;
			forceImpulse += engine->Ft() / steps;
			if ((i + 1) * 2 == steps)
				CHECK(pack.TripReason() == Trip::empty);
		}
		auto const moment{20.0 * 360 * 360 / (360 + 157)};
		CHECK(impulse == doctest::Approx(moment * 0.5));
		CHECK(forceImpulse == doctest::Approx(moment * 0.5 * 2 / 0.48));
		CHECK(pack.TripReason() == Trip::empty);
		REQUIRE(pack.LimitingSection().has_value());
		CHECK(*pack.LimitingSection() == 2);
		CHECK(pack.Section(2).chargeAh == doctest::Approx(0));
		CHECK(pack.Section(1).chargeAh == doctest::Approx(570 - 0.05));
		CHECK(pack.TakeSnapshot().deliveredKwh == doctest::Approx((720 - 360 * 0.072) * 360 * 0.5 / 3.6e6));
		CHECK_FALSE(engine->lineBreaker.IsClosed());
		CHECK_FALSE(engine->lineContactors.IsClosed());
		CHECK_FALSE(engine->FuseFlag);
		CHECK(engine->Im == 0);
		CHECK(engine->Itot == 0);
		CHECK(engine->EngineVoltage == 0);
		CHECK(engine->EnginePower == 0);
		CHECK(pack.Current() == 0);
		engine->MainCtrlActualPos = 0;
		engine->SetMainCtrlPos(0);
		CHECK_FALSE(engine->ResetTractionBatteryProtection());
		auto const saved{savedBattery(engine)};
		CHECK(saved.value("packsection", 0) == 3);
		test::vehicle resumed{constantCurrentVehicle(), 0.0, "test", 1};
		resumed->SnapshotLoad(saved);
		CHECK(resumed->TractionPack()->TripReason() == Trip::empty);
		CHECK(resumed->TractionPack()->LimitingSection() == pack.LimitingSection());
		CHECK_FALSE(resumed->MainSwitchCheck());
	}
}

TEST_CASE("battery traction: a saved section overload expires at the same instant even within a long step")
{
	auto definition{constantCurrentVehicle()};
	definition.set("Power", "AccuContinuousI", 300).set("Power", "AccuOverloadTime", 0.375);
	test::vehicle engine{definition, 0.0, "test", 1};
	connectMotors(engine, 3);
	setSeriesCurrent(engine, 360);
	engine->SeriesMotorTractionForce(0.2);
	auto const &pack{*engine->TractionPack()};
	REQUIRE(pack.Section(1).overloadTime == doctest::Approx(0.2));
	engine->SetMainCtrlPos(4);
	test::vehicle resumed{definition, 0.0, "test", 1};
	resumed->SnapshotLoad(savedBattery(engine));
	auto const &other{*resumed->TractionPack()};
	CHECK(resumed->MainCtrlPos() == 4);
	CHECK(resumed->MainCtrlActualPos == 3);
	CHECK(resumed->MainCircuitVoltage() == engine->MainCircuitVoltage());
	CHECK(other.Current() == pack.Current());
	CHECK(other.Section(1).overloadTime == pack.Section(1).overloadTime);
	for (auto *vehicle : {&engine.physics(), &resumed.physics()})
	{
		vehicle->SeriesMotorTractionForce(0.17);
		REQUIRE(vehicle->lineBreaker.IsClosed());
		CHECK(vehicle->TractionPack()->Section(0).overloadTime == doctest::Approx(0.37));
		vehicle->SeriesMotorTractionForce(0.1);
		CHECK(vehicle->Mm() == doctest::Approx((20.0 * 360 * 360 / (360 + 157)) * 0.05));
		CHECK_FALSE(vehicle->lineBreaker.IsClosed());
		CHECK_FALSE(vehicle->FuseFlag);
		CHECK(vehicle->TractionPack()->TripReason() == Trip::overload);
		CHECK(vehicle->TractionPack()->Current() == 0);
	}
	CHECK(pack.TakeSnapshot().deliveredKwh == other.TakeSnapshot().deliveredKwh);
	CHECK(pack.Section(0).chargeAh == other.Section(0).chargeAh);
	CHECK_FALSE(engine->ResetTractionBatteryProtection());
	engine->SetMainCtrlPos(0);
	CHECK_FALSE(engine->ResetTractionBatteryProtection());
	engine->MainCtrlActualPos = 0;
	REQUIRE(engine->FuseOn(range_t::local));
	CHECK(pack.TripReason() == Trip::none);
	CHECK_FALSE(pack.LimitingSection().has_value());
	CHECK_FALSE(engine->lineBreaker.IsClosed());
	CHECK_FALSE(engine->ResetTractionBatteryProtection());
}

TEST_CASE("battery traction: motor overload times only the branch and survives a save independently of the pack")
{
	auto definition{constantCurrentVehicle()};
	definition.set("Cntrl", "SCDelay", 0.35).set("Circuit", "ImaxLo", 320);
	test::vehicle engine{definition, 0.0, "test", 1};
	connectMotors(engine, 3);
	setSeriesCurrent(engine, 360);
	engine->SeriesMotorTractionForce(0.1);
	auto const entry{savedBattery(engine)};
	REQUIRE(entry.value("packmotortime", -1.0) == doctest::Approx(0.1));
	test::vehicle resumed{definition, 0.0, "test", 1};
	resumed->SnapshotLoad(entry);
	for (auto *vehicle : {&engine.physics(), &resumed.physics()})
	{
		vehicle->SeriesMotorTractionForce(0.07);
		REQUIRE_FALSE(vehicle->FuseFlag);
		vehicle->SeriesMotorTractionForce(0.01);
		CHECK(vehicle->FuseFlag);
		CHECK_FALSE(vehicle->lineBreaker.IsClosed());
		CHECK(vehicle->TractionPack()->TripReason() == Trip::none);
		CHECK(vehicle->TractionPack()->Current() == 0);
		CHECK(vehicle->Mm() == doctest::Approx((20.0 * 360 * 360 / (360 + 157)) * 0.5));
		CHECK(570 - vehicle->TractionPack()->Section(0).chargeAh == doctest::Approx(0.0175));
	}
}

TEST_CASE("battery traction: the coarse force step matches a hundred normal steps at standstill")
{
	test::vehicle coarse{epa42(), 0.0, "test", 1};
	connectMotors(coarse, 1);
	coarse.forces(1);
	test::vehicle fine{epa42(), 0.0, "test", 1};
	connectMotors(fine, 1);
	double impulse{};
	for (int step = 0; step < 100; ++step)
	{
		fine.forces(0.01);
		impulse += fine->Ft() * 0.01;
	}
	REQUIRE(impulse > 0);
	CHECK(coarse->Ft() == doctest::Approx(impulse).epsilon(1e-10));
	CHECK(coarse->Im == fine->Im);
	auto const &pack{*coarse->TractionPack()};
	auto const &other{*fine->TractionPack()};
	CHECK(pack.Section(0).chargeAh == other.Section(0).chargeAh);
	CHECK(pack.Section(0).polarizationVoltage == other.Section(0).polarizationVoltage);
	CHECK(pack.TakeSnapshot().deliveredKwh == other.TakeSnapshot().deliveredKwh);
}

TEST_CASE("battery traction: rest is accounted for once on every idle path while pause freezes a loaded pack")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	connectMotors(engine, 1);
	engine.forces(0.1);
	auto const &pack{*engine->TractionPack()};
	auto const before{pack.TakeSnapshot()};
	REQUIRE(before.sections[0].polarizationVoltage > 0);
	engine.forces(0);
	CHECK(pack.Current() == before.lastPoint.current);
	CHECK(pack.Section(0).chargeAh == before.sections[0].chargeAh);
	CHECK(pack.Section(0).polarizationVoltage == before.sections[0].polarizationVoltage);
	SUBCASE("coasting") { engine->lineContactors.Open(); }
	SUBCASE("no installed power") { engine->Power = 0; }
	SUBCASE("negative power") { engine->Power = -1; }
	SUBCASE("neutral")
	{
		engine->SetMainCtrlPos(0);
		engine->MainCtrlActualPos = 0;
		REQUIRE(engine->DirectionBackward());
		REQUIRE(engine->DirActive == 0);
	}
	SUBCASE("asleep")
	{
		REQUIRE(engine->CabDeactivisation(true));
		engine->SetSpeedForTest(0);
		engine->SetAccS(0);
		engine->LastSwitchingTime = 10;
		engine->switch_physics(false);
	}
	engine.forces(2);
	if (engine->CabActive == 0)
		CHECK_FALSE(engine->PhysicActivation());
	CHECK(pack.Current() == 0);
	CHECK(engine->Ft() == 0);
	CHECK(pack.Section(0).chargeAh == before.sections[0].chargeAh);
	CHECK(pack.TakeSnapshot().deliveredKwh == before.deliveredKwh);
	CHECK(pack.Section(0).polarizationVoltage == doctest::Approx(before.sections[0].polarizationVoltage * std::exp(-0.1)).epsilon(1e-10));
}

TEST_CASE("battery traction: PA, polarization and energy survive a text snapshot and corrupt packs are refused intact")
{
	test::vehicle engine{epa42(), 0.0, "test", 1};
	connectMotors(engine, 1);
	engine.forces(0.2);
	auto const &pack{*engine->TractionPack()};
	REQUIRE(pack.Section(0).polarizationVoltage > 0);
	for (auto const mode : {Mode::traction, Mode::isolated, Mode::charging})
	{
		if (mode != Mode::traction)
			REQUIRE(engine->SetTractionBatteryMode(mode));
		test::vehicle resumed{epa42(), 0.0, "test", 1};
		resumed->SnapshotLoad(savedBattery(engine));
		CHECK(resumed->TractionBatteryConnection().mode == mode);
		CHECK(resumed->lineBreaker.IsClosed() == engine->lineBreaker.IsClosed());
		CHECK(resumed->TractionPack()->Current() == pack.Current());
		CHECK(resumed->TractionPack()->TerminalVoltage() == pack.TerminalVoltage());
		CHECK(resumed->TractionPack()->Section(3).chargeAh == pack.Section(3).chargeAh);
		CHECK(resumed->TractionPack()->Section(3).polarizationVoltage == pack.Section(3).polarizationVoltage);
		CHECK(resumed->TractionPack()->TakeSnapshot().deliveredKwh == pack.TakeSnapshot().deliveredKwh);
	}
	for (auto const *key : {"tractionpack", "packmode", "packsection", "packsections"})
	{
		CAPTURE(key);
		test::vehicle other{epa42(), 0.0, "test", 1};
		auto broken{savedBattery(engine)};
		broken.set(key, 99);
		snap::take_refusals();
		other->SnapshotLoad(broken);
		CHECK_FALSE(snap::take_refusals().empty());
		CHECK(other->TractionBatteryConnection().mode == Mode::traction);
		CHECK(other->MainCtrlActualPos == 0);
		CHECK(other->TractionPack()->Section(3).chargeAh == 760);
	}
	test::vehicle wagon{test::definition::load("wagon")};
	CHECK_FALSE(savedBattery(wagon).has("tractionpack"));
}

TEST_CASE("battery traction: the section cuts out before the motor fuse and the idle tail is counted once")
{
	auto definition{constantCurrentVehicle()};
	definition.set("Power", "AccuRp", 0.0001).set("Power", "AccuContinuousI", 300).set("Power", "AccuOverloadTime", 0.005);
	definition.set("Cntrl", "SCDelay", 0.016).set("Circuit", "ImaxLo", 320);
	test::vehicle engine{definition, 0.0, "test", 1};
	connectMotors(engine, 3);
	setSeriesCurrent(engine, 360);
	engine->SeriesMotorTractionForce(1);
	auto const &pack{*engine->TractionPack()};
	CHECK(pack.TripReason() == Trip::overload);
	CHECK_FALSE(engine->FuseFlag);
	CHECK_FALSE(engine->lineBreaker.IsClosed());
	CHECK(savedBattery(engine).value("packmotortime", -1.0) == doctest::Approx(0.005));
	CHECK(570 - pack.Section(0).chargeAh == doctest::Approx(0.0005).epsilon(1e-8));
	auto const drop{360 * 0.009 * (1 - std::exp(-0.005 / 20)) * std::exp(-0.995 / 20)};
	CHECK(pack.Section(0).polarizationVoltage == doctest::Approx(drop).epsilon(1e-10));
}

TEST_CASE("battery traction: an overload expiring on a step boundary opens the breaker in that step")
{
	for (bool const motor : {true, false})
	{
		CAPTURE(motor);
		auto definition{constantCurrentVehicle()};
		definition.set("Cntrl", "SCDelay", 0.2).set("Circuit", "ImaxLo", motor ? 320 : 540);
		definition.set("Power", "AccuContinuousI", motor ? 800 : 300).set("Power", "AccuOverloadTime", 0.1);
		test::vehicle engine{definition, 0.0, "test", 1};
		connectMotors(engine, 3);
		setSeriesCurrent(engine, 360);
		for (int step = 0; step < 10; ++step)
		{
			REQUIRE(engine->lineBreaker.IsClosed());
			engine->SeriesMotorTractionForce(0.01);
		}
		CHECK_FALSE(engine->lineBreaker.IsClosed());
		CHECK(engine->FuseFlag == motor);
		CHECK(engine->TractionPack()->TripReason() == (motor ? Trip::none : Trip::overload));
		CHECK(engine->Im == 0);
		CHECK(engine->Ft() > 0);
		engine->SetMainCtrlPos(0);
		CHECK_FALSE(engine->FuseOn(range_t::local));
		engine->MainCtrlActualPos = 0;
		CHECK(engine->FuseOn(range_t::local));
		CHECK_FALSE(engine->FuseFlag);
		CHECK(engine->TractionPack()->TripReason() == Trip::none);
		CHECK_FALSE(engine->lineBreaker.IsClosed());
	}
}
