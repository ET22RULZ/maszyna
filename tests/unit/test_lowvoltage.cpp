#include "doctest.h"
#include "physics/components/lowvoltage.h"
#include "physics/components/auxiliarybattery.h"

#include <cmath>
#include <limits>

namespace
{
using Bus = physics::LowVoltageBus;
using Circuit = physics::LowVoltageCircuit;
using Supply = physics::LowVoltageSupply;
using doctest::Approx;
} // namespace

TEST_CASE("low voltage: the open battery switch isolates the control bus, not the battery terminals")
{
	Supply supply;
	auto &circuit{supply.Circuit()};
	auto const source{circuit.AddSource(Bus::battery, 100, 0.1)};
	auto const cable{circuit.Connect(Bus::battery, Bus::control, 0.1)};
	REQUIRE(source);
	REQUIRE(cable);
	supply.UpdateCircuit();
	CHECK(supply.BatteryVoltage() == Approx(100));
	CHECK(circuit.Current(*source) == Approx(0));
	CHECK(supply.Voltage24v() == 0);
	CHECK_FALSE(supply.IsAvailable());
	REQUIRE(supply.SwitchBattery(true));
	supply.UpdateCircuit();
	CHECK(supply.Voltage24v() == Approx(100));
	CHECK(supply.Is24vAvailable());
	CHECK_FALSE(supply.Is110vAvailable());
	CHECK(circuit.Current(*cable) == Approx(0));
}

TEST_CASE("low voltage: terminal, wire and contact drops follow the current of a resistive load")
{
	Supply supply;
	auto &circuit{supply.Circuit()};
	auto const source{circuit.AddSource(Bus::battery, 110, 0.1)};
	auto const cable{circuit.Connect(Bus::battery, Bus::control, 0.15)};
	auto const contact{circuit.Connect(Bus::control, Bus::converter, 0.05)};
	auto const load{circuit.AddLoad(Bus::converter, 10.7)};
	REQUIRE(source);
	REQUIRE(cable);
	REQUIRE(contact);
	REQUIRE(load);
	supply.ResetBattery();
	supply.UpdateCircuit();
	CHECK(supply.BatteryVoltage() == Approx(109));
	CHECK(supply.Voltage24v() == Approx(107.5));
	CHECK(circuit.Reading(Bus::converter).voltage == Approx(107));
	for (auto const id : {*source, *cable, *contact, *load})
		CHECK(circuit.Current(id) == Approx(10));
	CHECK(circuit.Reading(Bus::battery).sourceCurrent == Approx(10));
	CHECK(circuit.Reading(Bus::control).linkCurrent == Approx(0));
	CHECK(circuit.Reading(Bus::converter).loadCurrent == Approx(10));
	REQUIRE(circuit.SetEnabled(*contact, false));
	supply.UpdateCircuit();
	CHECK(supply.Voltage24v() == Approx(110));
	CHECK(circuit.Current(*contact) == 0);
	CHECK_FALSE(supply.Is110vAvailable());
}

TEST_CASE("low voltage: an independent supply can feed control and charge the battery through a closed link")
{
	Supply supply;
	auto &circuit{supply.Circuit()};
	auto const battery{circuit.AddSource(Bus::battery, 96, 0.2)};
	auto const converter{circuit.AddSource(Bus::converter, 110, 0.1)};
	auto const feeder{circuit.Connect(Bus::control, Bus::converter, 0.1)};
	REQUIRE(battery);
	REQUIRE(converter);
	REQUIRE(feeder);
	REQUIRE(circuit.Connect(Bus::control, Bus::battery, 0.2));
	REQUIRE(circuit.AddLoad(Bus::control, 5.3));
	supply.DisconnectBattery();
	supply.UpdateCircuit();
	CHECK(circuit.Current(*battery) == 0);
	CHECK(circuit.Current(*converter) == Approx(20));
	CHECK(circuit.Current(*feeder) == Approx(-20));
	CHECK(supply.Voltage24v() == Approx(106));
	CHECK(supply.Is110vAvailable());

	supply.ResetBattery();
	supply.UpdateCircuit();
	CHECK(circuit.Current(*battery) < 0);
	CHECK(supply.BatteryVoltage() > 96);
	CHECK(circuit.Current(*converter) + circuit.Current(*battery) == Approx(circuit.Reading(Bus::control).loadCurrent));
	REQUIRE(circuit.SetSource(*converter, 90, 0.2));
	supply.UpdateCircuit();
	CHECK(circuit.Current(*battery) > 0);
}

TEST_CASE("low voltage: no phantom voltage after losing the last feed or on floating islands")
{
	Supply supply;
	auto &circuit{supply.Circuit()};
	auto const source{circuit.AddSource(Bus::control, 24, 0.02)};
	REQUIRE(source);
	REQUIRE(circuit.Connect(Bus::battery, Bus::converter, 0.05));
	supply.ResetBattery();
	supply.UpdateCircuit();
	CHECK(supply.BatteryVoltage() == 0);
	CHECK(supply.Voltage24v() == Approx(24));
	CHECK_FALSE(supply.Is110vAvailable());
	REQUIRE(circuit.Connect(Bus::control, Bus::converter, 0.05));
	supply.UpdateCircuit();
	CHECK(supply.Is110vAvailable());
	REQUIRE(circuit.SetEnabled(*source, false));
	supply.UpdateCircuit();
	CHECK_FALSE(supply.IsAvailable());
	CHECK(supply.BatteryVoltage() == 0);
	for (auto const bus : {Bus::battery, Bus::control, Bus::converter})
	{
		auto const &reading{circuit.Reading(bus)};
		CHECK(reading.voltage == 0);
		CHECK(reading.sourceCurrent == 0);
		CHECK(reading.loadCurrent == 0);
		CHECK(reading.linkCurrent == 0);
	}
}

TEST_CASE("low voltage: fuses isolate faulty equipment and stay open until replaced")
{
	Circuit circuit;
	auto const source{circuit.AddSource(Bus::battery, 24, 0.05, 100)};
	auto const main{circuit.Connect(Bus::battery, Bus::control, 0.05, 80)};
	auto const normal{circuit.AddLoad(Bus::control, 5.9, 4)};
	auto const fault{circuit.AddLoad(Bus::control, 0.5, 10)};
	REQUIRE(source);
	REQUIRE(main);
	REQUIRE(normal);
	REQUIRE(fault);
	circuit.Update(true);
	CHECK(circuit.FuseBlown(*fault));
	CHECK_FALSE(circuit.FuseBlown(*normal));
	CHECK_FALSE(circuit.FuseBlown(*main));
	CHECK(circuit.Current(*fault) == 0);
	CHECK(circuit.Current(*normal) == Approx(4));
	CHECK(circuit.Current(*source) == Approx(4));
	circuit.Update(false);
	circuit.Update(true);
	CHECK(circuit.FuseBlown(*fault));
	REQUIRE(circuit.ReplaceFuse(*fault));
	circuit.Update(true);
	CHECK(circuit.FuseBlown(*fault));
	REQUIRE(circuit.SetEnabled(*fault, false));
	REQUIRE(circuit.ReplaceFuse(*fault));
	circuit.Update(true);
	CHECK_FALSE(circuit.FuseBlown(*fault));
	CHECK_FALSE(circuit.ReplaceFuse(*main));
}

TEST_CASE("low voltage: reverse overcurrent opens a link and loss of one feeder can blow the other")
{
	Circuit circuit;
	REQUIRE(circuit.AddSource(Bus::converter, 100, 0.1));
	auto const first{circuit.Connect(Bus::control, Bus::converter, 0.1, 4)};
	auto const second{circuit.Connect(Bus::converter, Bus::control, 0.1, 8)};
	REQUIRE(first);
	REQUIRE(second);
	REQUIRE(circuit.AddLoad(Bus::control, 9.85));
	circuit.Update(true);
	CHECK(circuit.FuseBlown(*first));
	CHECK(circuit.FuseBlown(*second));
	CHECK(circuit.Reading(Bus::control).voltage == 0);
	CHECK(circuit.Reading(Bus::converter).voltage == Approx(100));
	CHECK(circuit.Reading(Bus::converter).sourceCurrent == 0);
}

TEST_CASE("low voltage: a source fuse leaves its bus available to another feed")
{
	Circuit circuit;
	auto const weak{circuit.AddSource(Bus::control, 48, 0.1, 3)};
	auto const strong{circuit.AddSource(Bus::control, 48, 0.1, 15)};
	REQUIRE(weak);
	REQUIRE(strong);
	REQUIRE(circuit.AddLoad(Bus::control, 4.7));
	circuit.Update(true);
	CHECK(circuit.FuseBlown(*weak));
	CHECK(circuit.Current(*weak) == 0);
	CHECK(circuit.Current(*strong) == Approx(10));
}

TEST_CASE("low voltage: current and power balance on a three-bus mesh")
{
	Circuit circuit;
	auto const battery{circuit.AddSource(Bus::battery, 100, 0.15)};
	auto const generator{circuit.AddSource(Bus::converter, 110, 0.25)};
	auto const a{circuit.Connect(Bus::battery, Bus::control, 0.02)};
	auto const b{circuit.Connect(Bus::converter, Bus::battery, 0.04)};
	auto const c{circuit.Connect(Bus::converter, Bus::control, 0.01)};
	REQUIRE(battery);
	REQUIRE(generator);
	REQUIRE(a);
	REQUIRE(b);
	REQUIRE(c);
	REQUIRE(circuit.AddLoad(Bus::control, 3));
	REQUIRE(circuit.AddLoad(Bus::battery, 10));
	REQUIRE(circuit.AddLoad(Bus::converter, 20));
	circuit.Update(true);
	double loads{};
	for (auto const bus : {Bus::battery, Bus::control, Bus::converter})
	{
		auto const &reading{circuit.Reading(bus)};
		CHECK(reading.sourceCurrent == Approx(reading.loadCurrent + reading.linkCurrent));
		loads += reading.voltage * reading.loadCurrent;
	}
	auto const loss = [&circuit](Circuit::BranchId id, double ohms) {
		auto const amps{circuit.Current(id)};
		return amps * amps * ohms;
	};
	auto const input{100 * circuit.Current(*battery) + 110 * circuit.Current(*generator)};
	auto const wires{loss(*a, 0.02) + loss(*b, 0.04) + loss(*c, 0.01)};
	CHECK(input == Approx(loads + wires + loss(*battery, 0.15) + loss(*generator, 0.25)));
	circuit.Update(false);
	CHECK(circuit.Current(*a) == 0);
	CHECK(circuit.Current(*b) == 0);
	CHECK(circuit.Current(*battery) == Approx(100 / 10.15));
}

TEST_CASE("low voltage: invalid branches are rejected without switching the vehicle to the new circuit")
{
	Supply supply;
	supply.SetBattery(96);
	supply.SetSupply(24, true);
	auto &circuit{supply.Circuit()};
	CHECK_FALSE(circuit.Connect(Bus::control, Bus::control, 1));
	CHECK_FALSE(circuit.AddLoad(Bus::count, 1));
	CHECK_FALSE(circuit.AddSource(Bus::control, -1, 1));
	CHECK_FALSE(circuit.AddSource(Bus::control, 1, 0));
	CHECK_FALSE(circuit.AddLoad(Bus::battery, std::numeric_limits<double>::quiet_NaN()));
	CHECK_FALSE(circuit.AddLoad(Bus::battery, 1, -1));
	CHECK_FALSE(circuit.AddLoad(Bus::battery, std::numeric_limits<double>::infinity()));
	CHECK_FALSE(circuit.SetSource(0, 100, 1));
	CHECK_FALSE(circuit.SetEnabled(0, false));
	CHECK_FALSE(circuit.ReplaceFuse(0));
	CHECK_FALSE(supply.HasCircuit());
	supply.UpdateCircuit();
	CHECK(supply.BatteryVoltage() == 96);
	CHECK(supply.Voltage24v() == 24);
	CHECK(supply.Is110vAvailable());
	auto const load{circuit.AddLoad(Bus::control, 1)};
	REQUIRE(load);
	CHECK_FALSE(circuit.SetSource(*load, 10, 0.1));
}

TEST_CASE("low voltage: a series battery source reproduces the Pb and NiFe terminal samples without advancing charge")
{
	auto const check = [](auto &pack) {
		using Port = physics::StoragePort;
		REQUIRE(pack.Initialize(0.7));
		Port::Connection const discharge{Port::Mode::discharge, 1};
		Port::Source source;
		REQUIRE(pack.Describe(discharge, source));
		REQUIRE(source.segments.size() == 1);
		auto const &segment{source.segments.front()};
		Circuit circuit;
		auto const battery{circuit.AddSource(Bus::battery, segment.emf, segment.resistance)};
		REQUIRE(battery);
		REQUIRE(circuit.Connect(Bus::battery, Bus::control, 0.02));
		REQUIRE(circuit.AddLoad(Bus::control, 4));
		circuit.Update(true);
		auto const amps{circuit.Current(*battery)};
		CHECK(amps > 0);
		CHECK(amps < pack.CurrentLimits(discharge, 1).discharge);
		Port::Result step;
		REQUIRE(pack.Evaluate({discharge, amps, 1}, step));
		CHECK(step.point.voltage == Approx(circuit.Reading(Bus::battery).voltage));
		CHECK(step.point.voltage == Approx(amps * 4.02));
		CHECK(pack.StateOfCharge() == Approx(0.7));
	};

	physics::AuxiliaryBattery lead;
	auto &pb{lead.config};
	pb.sectionCount = 1;
	pb.cellsPerSection = 12;
	pb.capacityAh = 60;
	pb.ocv = {{0, 1.94}, {1, 2.12}};
	pb.cellOhmicResistance = 0.003;
	pb.timeConstant = 30;
	pb.peakCurrent = 40;
	pb.minCellVoltage = 1.7;
	pb.maxCellVoltage = 2.45;
	check(lead);

	physics::AuxiliaryBatteryFor<physics::StorageTechnology::nickelIron> nickel;
	auto &ni{nickel.config};
	ni.cellCount = 20;
	ni.capacityAh = 60;
	ni.ocv = {{0, 1.1}, {1, 1.38}};
	ni.cellOhmicResistance = 0.00325;
	ni.discharge = {{0.0025, 15}, {0.003, 140}};
	ni.charge = {{0.005, 15}, {0.01025, 187}};
	ni.peakCurrent = 40;
	ni.minCellVoltage = 1;
	ni.maxCellVoltage = 1.8;
	ni.efficiencyEmpty = 0.95;
	ni.efficiencyFull = 0.55;
	check(nickel);
}

TEST_CASE("LV equipment: cab lights have separate switches, a regulated instrument lamp and a local fuse")
{
	using Device = Supply::Device;
	Supply supply;
	auto &net{supply.Circuit()};
	REQUIRE(net.AddSource(Bus::control, 100, 0.1));
	auto const cab{net.AddBulb(Bus::control, {100, 60, 0.1, 0.05}).value()};
	auto const panel{net.AddPowerLoad(Bus::control, 20, 70).value()};
	auto const fused{net.AddBulb(Bus::control, {100, 60, 0.1, 0.05}, 2).value()};
	CHECK_FALSE(supply.Wire(Device::cab, cab, 3));
	CHECK_FALSE(supply.Wire(Device::windowHeat, cab));
	REQUIRE(supply.Wire(Device::cab, cab, 1));
	REQUIRE(supply.Wire(Device::cab, fused, 2));
	REQUIRE(supply.Wire(Device::instruments, panel));
	supply.SwitchCabLight(1, true);
	supply.SwitchInstruments(true);
	REQUIRE(supply.UpdateCircuit(1));
	CHECK(supply.Level(Device::cab, 0, 1) > 0.99);
	CHECK(supply.Level(Device::cab, 1, 2) == 0);
	CHECK(supply.Level(Device::instruments, 0) == Approx(1));
	supply.SwitchCabLight(2, true);
	supply.SwitchInstruments(false);
	REQUIRE(supply.UpdateCircuit(0.1));
	CHECK(net.FuseBlown(fused));
	CHECK(supply.Level(Device::cab, 0, 1) > 0.99);
	CHECK(supply.Level(Device::instruments, 1) == 0);
}
