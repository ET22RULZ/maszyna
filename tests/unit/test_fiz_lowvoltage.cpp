#include "stdafx.h"
#include "doctest.h"
#include "eu07battery.h"
#include "logcapture.h"
#include "vehicle.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <string>
#include <string_view>

namespace
{
using Bus = physics::LowVoltageBus;
using Device = physics::LowVoltageSupply::Device;
using doctest::Approx;

auto example()
{
	return test::definition::source("docs/4e_v1/4e.fiz");
}

std::string block(std::string_view rows)
{
	return std::format("\nLowVoltage:\n{}\nEND-LV\n", rows);
}

constexpr std::string_view lead{
    "Battery Model=LeadAcid Cells=12 Ah=100 SOC=0.75 R0=0.0006 Rp=0.0002 Tau=25 MinV=1.7 MaxV=2.5 "
    "PeakA=150 ChargeA=60 Efficiency=0.9 OCV=0:1.9,0.5:2.02,1:2.12"};

auto coil(physics::LowVoltageCircuit const &net, std::string_view name)
{
	for (std::size_t i = 0; i < net.CoilCount(); ++i)
	{
		auto const id{net.CoilBranch(i)};
		if (net.ContactorAt(id).Definition().name == name)
			return id;
	}
	throw std::runtime_error(std::format("missing winding {}", name));
}

void rejects(std::string const &text, std::string_view message)
{
	test::log_capture const log;
	physics::Vehicle engine(0, "test", "test", 0);
	CAPTURE(text);
	CHECK_FALSE(engine.LoadFIZ_Text(text));
	CHECK_FALSE(engine.lowVoltage.HasCircuit());
	CHECK(std::ranges::any_of(log.lines(), [message](std::string_view line) {
		return line.starts_with("LowVoltage row") && line.find(message) != std::string_view::npos;
	}));
}
} // namespace

TEST_CASE("fiz LV: complete EU07 reads the reference NiFe pack, drives the equipment and recharges")
{
	test::vehicle loco{example()};
	REQUIRE(loco->Power == 2000);
	CHECK(loco->Vmax() == 125);
	auto &s{loco->lowVoltage};
	auto &net{s.Circuit()};
	REQUIRE(s.HasCircuit());
	REQUIRE(net.Rotary());
	REQUIRE(net.Charging());
	REQUIRE(net.Charging()->bac);
	REQUIRE(net.Compressor());
	CHECK(net.HasValveCoils());
	CHECK(net.HasProgram());
	REQUIRE(std::holds_alternative<test::Eu07Battery>(net.BatteryAt(0)));
	auto const &pack{std::get<test::Eu07Battery>(net.BatteryAt(0))};
	auto const expected{test::Eu07BatteryConfig()};
	CHECK(pack.config.cellCount == expected.cellCount);
	CHECK(pack.config.capacityAh == expected.capacityAh);
	CHECK(pack.config.charge.slow.seconds == expected.charge.slow.seconds);
	CHECK(pack.config.ocv.size() == expected.ocv.size());
	s.SwitchBattery(true);
	loco->UpdateBatteryVoltage(0.1);
	REQUIRE(s.CircuitSettled());
	CHECK(s.Meters().soc == Approx(80).epsilon(0.001));
	CHECK(s.Meters().batteryCurrent >= 2.99);
	CHECK(s.Meters().controlVoltage > 90);
	CHECK(s.Level(Device::hasler, -1) == 0);
	auto const initial{s.Meters().loadCurrent};
	s.SwitchInstruments(true);
	loco->UpdateBatteryVoltage(0.5);
	CHECK(s.Level(Device::hasler, -1) > 0);
	CHECK(s.Level(Device::instruments, -1) > 0);
	CHECK(s.Meters().loadCurrent > initial);
	s.SwitchInstruments(false);

	loco->ConverterSwitch(true, range_t::local);
	loco->pantographCircuit.SetSupplyVoltage(3000);
	loco->lineBreaker.Close();
	loco->ConverterCheck(0.01);
	REQUIRE(loco->converter.IsRunning());
	loco->UpdateBatteryVoltage(5);
	REQUIRE(s.CircuitSettled());
	CHECK(s.Meters().rpm > 0);
	CHECK(s.Meters().contactorClosed);
	CHECK(s.Meters().charging);
	CHECK(s.Meters().batteryCurrent >= -15.001);
	loco->lineBreaker.Open();
	loco->pantographCircuit.SetSupplyVoltage(0);
	loco->ConverterCheck(0.01);
	loco->UpdateBatteryVoltage(5);
	CHECK(s.Meters().batteryCurrent > 0);
	CHECK_FALSE(s.Meters().contactorClosed);
	CHECK_FALSE(s.Meters().fuseBlown);
}

TEST_CASE("fiz LV: EU07 coils switch in parallel on SCDelay and SCDDelay and follow an interlocked transition")
{
	test::vehicle loco{example()};
	auto &net{loco->lowVoltage.Circuit()};
	loco->lowVoltage.SwitchBattery(true);
	loco->UpdateBatteryVoltage(0.01);
	auto const line1{coil(net, "L1")};
	auto const line2{coil(net, "L2")};
	loco->MainCtrlActualPos = 1;
	loco->UpdateBatteryVoltage(0.259);
	CHECK_FALSE(net.ContactorAt(line1).Closed());
	CHECK_FALSE(net.ContactorAt(line2).Closed());
	CHECK(net.Current(line1) > 0.3);
	CHECK(net.Current(line2) > 0.3);
	loco->UpdateBatteryVoltage(0.001);
	CHECK(net.ContactorAt(line1).Closed());
	CHECK(net.ContactorAt(line2).Closed());
	loco->MainCtrlActualPos = 28;
	loco->UpdateBatteryVoltage(0.3);
	REQUIRE(net.Synchronized());
	auto const series{coil(net, "Series")};
	auto const parallel{coil(net, "Parallel")};
	CHECK(net.ContactorAt(series).Closed());
	loco->MainCtrlActualPos = 29;
	loco->UpdateBatteryVoltage(0.12);
	CHECK(net.ContactorAt(series).Closed());
	CHECK_FALSE(net.Commanded(parallel));
	loco->UpdateBatteryVoltage(0.16);
	CHECK_FALSE(net.ContactorAt(series).Closed());
	CHECK(net.ContactorAt(parallel).Closed());
	loco->MainCtrlActualPos = 0;
	loco->UpdateBatteryVoltage(0.049);
	CHECK(net.ContactorAt(line1).Closed());
	loco->UpdateBatteryVoltage(0.001);
	CHECK_FALSE(net.ContactorAt(line1).Closed());
	CHECK_FALSE(net.ContactorAt(line2).Closed());
}

TEST_CASE("fiz LV: a broken parallel-group winding holds the interlock but never changes the controller")
{
	auto text{example().text()};
	text.insert(text.find("Coil Id=Parallel") + std::string_view{"Coil Id=Parallel"}.size(), " Open=Yes");
	physics::Vehicle engine(0, "4e", "test", 0);
	REQUIRE(engine.LoadFIZ_Text(text));
	auto &net{engine.lowVoltage.Circuit()};
	engine.lowVoltage.SwitchBattery(true);
	engine.MainCtrlActualPos = 28;
	engine.UpdateBatteryVoltage(0.3);
	REQUIRE(net.Synchronized());
	engine.MainCtrlActualPos = 29;
	engine.UpdateBatteryVoltage(0.6);
	CHECK_FALSE(net.Synchronized());
	CHECK(net.InTransition());
	CHECK_FALSE(net.ContactorAt(coil(net, "Parallel")).Closed());
	CHECK(engine.MainCtrlActualPos == 29);
	engine.MainCtrlActualPos = 30;
	engine.UpdateBatteryVoltage(0.3);
	CHECK(net.ObservedPosition().main == 30);
	CHECK(engine.MainCtrlActualPos == 30);
	engine.MainCtrlActualPos = 0;
	engine.UpdateBatteryVoltage(0.1);
	CHECK(net.Synchronized());
}

TEST_CASE("fiz LV: a lead-acid auxiliary pack is independent of EPA42 traction and can be removed on reload")
{
	physics::Vehicle loco(0, "epa42", "epa42", 0);
	auto const original{test::definition::source("docs/epa42_v1/epa42-test.fiz").text()};
	auto const text{original + block(std::format("{} CapacitySOH=0.8 ResistanceSOH=1.5 Temp=-10\n"
	    "Link From=Battery To=Control R=0.04 Fuse=60\nLoad Type=Current A=4 Knee=15\nJumpers Control=0.025", lead))};
	REQUIRE(loco.LoadFIZ_Text(text));
	REQUIRE(loco.TractionPack());
	auto &s{loco.lowVoltage};
	REQUIRE(s.HasJumpers());
	CHECK(s.config.controlJumperOhms == 0.025);
	auto const start{loco.TractionPack()->StateOfCharge()};
	s.SwitchBattery(true);
	REQUIRE(s.UpdateCircuit(1));
	CHECK(s.Meters().batteryCurrent == Approx(4));
	CHECK(s.Meters().soh == Approx(80));
	CHECK(s.Meters().temperatureC == Approx(-10));
	CHECK(s.Meters().controlVoltage < 25);
	CHECK(loco.TractionPack()->StateOfCharge() == start);
	REQUIRE(loco.LoadFIZ_Text(text));
	CHECK(s.Circuit().BranchCount() == 3);
	REQUIRE(loco.LoadFIZ_Text(original));
	CHECK_FALSE(s.HasCircuit());
	CHECK(s.Connections().empty());
	CHECK_FALSE(s.Meters().valid);
	CHECK(s.BatteryVoltage() == 110);
	REQUIRE(loco.TractionPack());
}

TEST_CASE("fiz LV: NiCd, axle supply, DC converter, starter, contact and wired loads")
{
	auto text{example().text()};
	text.replace(text.find("Model=NiFe"), 10, "Model=NiCd");
	text.erase(text.find("Rotary Id="));
	text += R"(Link From=Battery To=Control R=0.04
Supply Drive=Axle Bus=Control V=110 R=0.1 A=25 Efficiency=0.8 CutIn=100 Rated=200
Supply Drive=DCDC Input=Control Bus=Electronics V=24 R=0.1 A=10 Efficiency=0.9 CutIn=40 Rated=80
Load Bus=Electronics Type=Power W=48 Knee=18
Starter Bus=Starter R=0.1
Winding Name=K V=100 R=100 L=1 Pickup=0.7 Dropout=0.2 Close=0.05 Open=0.03
Coil Id=K1 Coil=K
Contact Coil=K1 From=Control To=Auxiliary R=0.01 NC=Yes
Load Bus=Auxiliary Type=Resistor R=100
END-LV
)";
	physics::Vehicle loco(0, "test", "test", 0);
	REQUIRE(loco.LoadFIZ_Text(text));
	auto &net{loco.lowVoltage.Circuit()};
	using Cadmium = physics::AuxiliaryBatteryFor<physics::StorageTechnology::nickelCadmium>;
	CHECK(std::holds_alternative<Cadmium>(net.BatteryAt(0)));
	CHECK(net.HasStarter());
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Reading(Bus::electronics).voltage > 23);
	CHECK(net.Reading(Bus::auxiliary).voltage > 90);
}

TEST_CASE("fiz LV: invalid tables and component errors fail without installing any branches")
{
	auto const header{std::string{"Light: LMaxVoltage=24\n"}};
	rejects(header + "LowVoltage:\nJumpers Control=0.02\n", "END-LV");
	rejects(header + block(""), "empty circuit");
	rejects(header + block("Jumpers Control=0.1") + block("Jumpers Converter=0.1"), "unknown row");
	for (auto const bad : {"SOC=1", "Typo=2", "=", "Ah", "Fuse=-1", "Temp=nan", "Temp=40C", "CapacitySOH=1.2"})
		rejects(header + block(std::format("{} {}", lead, bad)), "");
	rejects(header + block(std::format("{}\nLoad Device=HaslerBacklight Type=Current A=2 Knee=15", lead)), "incompatible");
	rejects(header + block("Jumpers Control=-0.1"), "jumpers");
	rejects(header + block("Load Type=Power Bus=Unknown W=10 Knee=15"), "Unknown");
	rejects(header + block("Position At=1:0 On=K1"), "K1");
	rejects(header + block("Link From=Battery To=Control R=0.1\nPosition At=1:0 On=-"), "positions");
	rejects(header + block("Load Type=Current A=2 Knee=15 Id=X\nLoad Type=Resistor R=20 Id=X"), "duplicate Id");
	rejects(header + block("Load Type=Resistor R=10\nLoad Type=Power W=15"), "missing Knee");
	rejects(header + block("Load Type=Current A=2 Knee=15\nLoad Type=Motor R=10"), "missing");
	rejects(header + block(std::string{lead} + ",0.4:2.14"), "OCV");
}

TEST_CASE("fiz LV: the shipped example opens from disk and reloading the legacy definition removes all wiring")
{
	physics::Vehicle engine(0, "4e", "test", 0);
	REQUIRE(engine.LoadFIZ(std::string{EU07_UNIT_TESTS_DATA} + "/../../../docs/4e_v1/"));
	auto &s{engine.lowVoltage};
	REQUIRE(s.HasCircuit());
	CHECK(s.Connections().size() == 24);
	auto const branches{s.Circuit().BranchCount()};
	auto const legacy{test::definition::fiz("4e_v1/4e").text()};
	CHECK_FALSE(engine.LoadFIZ_Text(legacy + block("Load Type=Resistor R=12\nInvalid")));
	CHECK(s.Circuit().BranchCount() == branches);
	CHECK(s.Circuit().HasProgram());
	REQUIRE(engine.LoadFIZ_Text(legacy));
	CHECK_FALSE(s.HasCircuit());
	CHECK(s.Connections().empty());
	CHECK_FALSE(s.Circuit().HasProgram());
	CHECK(s.config.nominalBatteryVoltage == 110);
}

TEST_CASE("fiz LV: electronic and diode isolation, a damaged cable and an open battery")
{
	physics::Vehicle loco(0, "test", "test", 0);
	for (auto const mode : {"Electronic Limit=10", "Diode Drop=0.7"})
	{
		auto const rows{std::format("{} Open=Yes\nSupply Id=DC Drive=Static Bus=Converter V=28 R=0.1 A=30 Efficiency=0.9 CutIn=1800 Rated=3000\n"
		    "Charger Source=DC Type={} FeederR=0.02 CableR=0.04 Fuse=30 I2t=90\n"
		    "Link From=Control To=Auxiliary R=0.1 ExtraR=0.15\nLoad Bus=Auxiliary Type=Current A=2 Knee=15", lead, mode)};
		REQUIRE(loco.LoadFIZ_Text("Light: LMaxVoltage=24\n" + block(rows)));
		auto &net{loco.lowVoltage.Circuit()};
		REQUIRE(net.SetInputs({0, 0, 3000}));
		REQUIRE(net.Update(true, 0.1));
		CHECK(net.Current(0) == 0);
		CHECK(net.Reading(Bus::control).voltage > 26);
		CHECK(net.Reading(Bus::control).voltage - net.Reading(Bus::auxiliary).voltage == Approx(0.5));
	}
}

TEST_CASE("fiz LV: the block may precede the vehicle, with indentation and comments")
{
	physics::Vehicle engine(0, "4e", "test", 0);
	auto const text{std::format("\tLowVoltage:\t\n\t// terminal battery\n\t{}\n\tLink\tFrom=Battery To=Control R=0.04 Fuse=60\n"
	    "\tLoad Type=Current A=4 Knee=15\n\tEND-LV\t\n{}", lead, test::definition::fiz("4e_v1/4e").set("Light", "LMaxVoltage", 24).text())};
	REQUIRE(engine.LoadFIZ_Text(text));
	auto &s{engine.lowVoltage};
	s.SwitchBattery(true);
	REQUIRE(s.UpdateCircuit(1));
	CHECK(s.Meters().batteryVoltage - s.Meters().controlVoltage == Approx(0.16));
	s.DisconnectBattery();
	REQUIRE(s.UpdateCircuit(1));
	CHECK(s.Meters().batteryVoltage > 23);
	CHECK(s.Meters().controlVoltage == 0);
}
