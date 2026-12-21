#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "logcapture.h"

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
