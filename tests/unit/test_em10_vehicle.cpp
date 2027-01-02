/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "doctest.h"
#include "drive.h"
#include "consist.h"

#include "physics/components/drive.h"
#include "physics/vehicle.h"
#include "simulation/simulationsnapshot.h"
#include "vehicle/enginestart.h"
#include "vehicle/em10driver.h"

#include <cmath>

namespace
{
std::string definition(std::string const &options = {}, int positions = 14)
{
	return "Param. M=72000 PWR=960 Vmax=80\n"
	       "Wheels: D=1.1 Axle=BoBo\n"
	       "Power: EnginePower=CurrentCollector MaxVoltage=4000 MinV=2000\n"
	       "Engine: EngineType=ElectricSeriesMotor Volt=3000 Trans=16:71 TransEff=0.96 " + options +
	       "\nCntrl. MCPN=" + std::to_string(positions) + " SCPN=0\n";
}

void powerUp(physics::Vehicle &v, std::string const &options = {})
{
	REQUIRE(v.LoadFIZ_Text(definition("DCControl=Thyristor " + options)));
	REQUIRE(v.EM10Circuit() != nullptr);
	REQUIRE(v.CheckLocomotiveParameters(false, 1));
	v.CabActive = 1;
	v.lineBreaker.Close();
	v.protection.config.hasPressureSwitch = false;
	v.pantographCircuit.SetSupplyVoltage(3000.0);
}

double step(physics::Vehicle &v, double dt = 0.01)
{
	v.Drive().UpdateEngineVoltage(v, dt);
	return v.TractionForce(dt);
}

void prepare(physics::Vehicle &v, std::string const &options = {})
{
	powerUp(v, options);
	REQUIRE(v.SetEM10GroupContactors(true));
	step(v, 1.0);
	REQUIRE(v.EM10Switchgear().Status().bypass);
	REQUIRE(v.DirectionForward());
}

test::definition em10Fixture()
{
	// Borrow the 4E auxiliary equipment and brakes solely to exercise the full movement loop.
	auto fixture{test::definition::fiz("4e_v1/4e")};
	fixture.remove("RList").remove("MotorParamTable0").remove("Circuit");
	fixture.set("Engine", "DCControl", "Thyristor").set("Engine", "Trans", "16:71").set("Engine", "Volt", 3000);
	fixture.set("Wheels", "D", 1.1).set("Cntrl", "MCPN", 14).set("Cntrl", "SCPN", 0);
	fixture.set("Brake", "MinCP", 7.0).set("Brake", "MaxCP", 8.0);
	return fixture;
}
} // namespace

TEST_CASE("EM10 - only an explicit thyristor definition selects the circuit")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	REQUIRE(v.LoadFIZ_Text(definition()));
	CHECK(v.EM10Circuit() == nullptr);
	auto const &series{v.Drive()};
	REQUIRE(v.LoadFIZ_Text(definition("DCControl=Thyristor")));
	CHECK(&series != &v.Drive());
	REQUIRE(v.LoadFIZ_Text(definition()));
	CHECK(v.EM10Circuit() == nullptr);
	CHECK(&series == &v.Drive());
}

TEST_CASE("EM10 - reject malformed NJH schedules and incompatible vehicle parameters")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	for (auto const bad : {"1:2", "1:2:3:4:5:6:7:8:9:10:11:12:13:311", "1:2:3:4:5:6:7:8:9:10:11:12:13:13",
	                       "1:2:3:4:5:6:7:8:9:10:11:12:13:nan", "1:2:3:4:5:6:7:8:9:10:11:12:13:14:15"})
	{
		CHECK_FALSE(v.LoadFIZ_Text(definition(std::string{"DCControl=Thyristor NJHCurrents="} + bad)));
	}
	CHECK_FALSE(v.LoadFIZ_Text(definition("DCControl=Thyristor ChopperInductance=-1")));
	CHECK_FALSE(v.LoadFIZ_Text(definition("DCControl=Thyristor ChopperInductance=0.5x")));
	CHECK_FALSE(v.LoadFIZ_Text(definition("DCControl=Thyristor FilterResistance=0")));
	CHECK_FALSE(v.LoadFIZ_Text(definition("DCControl=Thyristor FilterCapacitance=nan")));
	CHECK_FALSE(v.LoadFIZ_Text(definition("DCControl=Thyristor", 13)));
	auto twoAxles{definition("DCControl=Thyristor")};
	twoAxles.replace(twoAxles.find("BoBo"), 4, "Bo");
	CHECK_FALSE(v.LoadFIZ_Text(twoAxles));
	CHECK(v.EM10Circuit() == nullptr);
}

TEST_CASE("EM10 - NJH controls both PT currents and the wire sees their input")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v, "NJHCurrents=40:60:80:110:130:150:170:190:210:220:240:260:290:310");
	CHECK(step(v) == 0.0);
	REQUIRE(v.IncMainCtrl(1));
	CHECK(step(v, 1.0) > 0.0);
	CHECK(v.ShowCurrent(1) == doctest::Approx(40.0));
	REQUIRE(v.IncMainCtrl(13));
	CHECK_FALSE(v.IncMainCtrl(1));
	auto const force{step(v, 6.0)};
	CHECK(v.MainCtrlActualPos == 14);
	CHECK(v.lineContactors.IsClosed());
	CHECK_FALSE(v.ResistorsFlag);
	CHECK(v.ShowCurrent(1) == doctest::Approx(310.0));
	CHECK(v.ShowCurrent(2) == doctest::Approx(310.0));
	CHECK(v.CatenaryCurrent() == doctest::Approx(2.0 * 310.0 * 2.0 * 310.0 * 0.6319 / 3000.0));
	CHECK(v.ShowCurrent(0) == doctest::Approx(v.CatenaryCurrent()));
	CHECK(v.EnginePower == doctest::Approx(v.CatenaryCurrent() * 3.0));
	CHECK(force == doctest::Approx(4.0 * v.EM10Circuit()->Branches()[0].moment[0] * 71.0 / 16.0 * 0.96 / 0.55));
	REQUIRE(v.DecMainCtrl(1));
	step(v);
	CHECK(v.ShowCurrent(2) == doctest::Approx(290.0));
	REQUIRE(v.DecMainCtrl(13));
	CHECK(step(v) == 0.0);
	CHECK(v.lineContactors.IsClosed()); // SG hold independently of NJH
	CHECK(v.CatenaryCurrent() == 0.0);
}

TEST_CASE("EM10 - reverser, breaker, contactor and fuse cut traction")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	v.SetMainCtrlPos(14);
	REQUIRE(step(v, 3.0) > 0.0);
	CHECK(v.ShowCurrent(1) == doctest::Approx(155.0));
	SUBCASE("WG released") { REQUIRE(v.SetEM10GroupContactors(false)); }
	SUBCASE("breaker") { v.lineBreaker.Open(); }
	SUBCASE("forced open") { v.lineContactors.ForceOpen(true); }
	SUBCASE("fuse") { v.FuseFlag = true; }
	SUBCASE("braking") { v.brakes.electrodynamic.on = true; }
	SUBCASE("pressure switch")
	{
		v.protection.config.hasPressureSwitch = true;
		v.brakePipe.SetPressure(0.0);
	}
	SUBCASE("lost supply") { v.pantographCircuit.SetSupplyVoltage(0.0); }
	auto const brakingAtEntry{v.brakes.electrodynamic.on};
	CHECK(step(v) == 0.0);
	CHECK(v.ShowCurrent(1) == 0.0);
	CHECK(v.CatenaryCurrent() == 0.0);
	CHECK(v.lineContactors.IsClosed() == (brakingAtEntry || v.protection.PressureSwitchTripped()));
}

TEST_CASE("EM10 - reverse traction falls off at high speed")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	REQUIRE(v.DirectionBackward());
	REQUIRE(v.DirectionBackward());
	v.SetMainCtrlPos(14);
	auto const start{step(v, 6.0)};
	CHECK(start < 0.0);
	v.SetSpeedForTest(-60.0);
	auto const running{step(v)};
	CHECK(running < 0.0);
	CHECK(running > start);
	CHECK(v.ShowCurrent(1) < 310.0);
}

TEST_CASE("EM10 - third axle creep changes PT2 and ST4 independently of PT1")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	v.SetMainCtrlPos(14);
	v.WheelsetsForTest().config.enabled = true;
	v.WheelsetsForTest().RestoreSlips(std::array{0.0, 0.0, 0.2, 0.0});
	step(v, 6.0);
	auto const &groups{v.EM10Circuit()->Branches()};
	CHECK(groups[1].duty > groups[0].duty);
	CHECK(groups[1].moment[1] < groups[1].moment[0]);
	CHECK(groups[0].moment[0] == groups[0].moment[1]);
	v.WheelsetsForTest().RestoreSlips(std::array{0.0, 0.0, 25.0, 0.0});
	step(v);
	CHECK(v.ShowCurrent(1) == doctest::Approx(310.0));
	CHECK(v.ShowCurrent(2) < v.ShowCurrent(1));
}

TEST_CASE("EM10 - a snapshot resumes both regulators and current decays off the wire")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v, "ChopperInductance=0.1");
	v.SetMainCtrlPos(14);
	step(v, 2.0);
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	REQUIRE(saved.numbers("em10pt").size() == 10);
	auto const force{step(v)};
	auto const current{v.CatenaryCurrent()};
	step(v, 4.0);
	v.SnapshotLoad(saved);
	CHECK(step(v) == doctest::Approx(force));
	CHECK(v.CatenaryCurrent() == doctest::Approx(current));
	auto const before{v.ShowCurrent(1)};
	v.lineBreaker.Open();
	step(v);
	CHECK(v.CatenaryCurrent() == 0.0);
	CHECK(v.ShowCurrent(1) > 0.0);
	CHECK(v.ShowCurrent(1) < before);
}

TEST_CASE("EM10 - an invalid second group cannot partially overwrite a circuit")
{
	physics::em10::TractionCircuit circuit;
	auto saved{circuit.Branches()};
	saved[0].reference = 150.0;
	saved[1].duty = 1.1;
	CHECK_FALSE(circuit.Restore(saved));
	CHECK(circuit.Branches()[0].reference == 0.0);
	saved[1].duty = 1.0;
	saved[1].moment[0] = 100.0;
	CHECK_FALSE(circuit.Restore(saved));
	CHECK(circuit.Branches()[0].reference == 0.0);
}

TEST_CASE("EM10 - a complete vehicle starts from cold under 3 kV without a resistor list")
{
	auto fixture{em10Fixture()};
	test::vehicle loco{fixture, 0.0, "test", 1};
	auto const driver{test::driving(loco)};
	test::track const track{.friction = 0.25, .voltage = test::catenary_3kv, .name = "EM10"};
	REQUIRE(test::start_up(driver, track));
	test::release_brakes(driver.cab);
	test::drive(driver, track, 30.0);
	REQUIRE(loco->DirectionBackward());
	REQUIRE(loco->SetEM10GroupContactors(true));
	REQUIRE(loco->DirectionForward());
	REQUIRE(loco->IncMainCtrl(7));
	test::drive(driver, track, 6.0);
	CHECK(loco->Vel > 1.0);
	CHECK(loco->ShowCurrent(1) == doctest::Approx(155.0));
	CHECK(loco->ShowCurrent(2) == doctest::Approx(155.0));
	CHECK(loco->CatenaryCurrent() > 0.0);
	REQUIRE(loco->DecMainCtrl(7));
	loco.run(0.1, track);
	CHECK(loco->ShowCurrent(1) == 0.0);
	CHECK(loco->lineContactors.IsClosed());
	REQUIRE(loco->SetEM10GroupContactors(false));
	CHECK_FALSE(loco->lineContactors.IsClosed());
}

TEST_CASE("EM10 - PCF charges in neutral and SCF must close before either converter fires")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	powerUp(v, "FilterResistance=200 FilterCapacitance=0.005");
	auto const &gear{v.EM10Switchgear().Status()};
	REQUIRE(v.SetEM10GroupContactors(true));
	CHECK(step(v, 0.5) == 0.0);
	CHECK(gear.voltage == doctest::Approx(3000.0 * (1.0 - std::exp(-0.5))));
	CHECK(v.CatenaryCurrent() == doctest::Approx(0.005 * gear.voltage / 0.5));
	CHECK_FALSE(gear.bypass);
	REQUIRE(v.DirectionForward());
	REQUIRE(v.IncMainCtrl(1));
	CHECK(step(v, 0.9) == 0.0);
	CHECK_FALSE(gear.bypass);
	CHECK(step(v, 0.1) == 0.0);
	CHECK(gear.bypass);
	CHECK(gear.voltage == doctest::Approx(3000.0));
	CHECK(step(v) > 0.0);
	v.lineBreaker.Open();
	CHECK(step(v) == 0.0);
	CHECK_FALSE(gear.bypass);
	CHECK_FALSE(gear.armed);
	CHECK(gear.voltage == 0.0);
	v.lineBreaker.Close();
	step(v, 2.0);
	CHECK(step(v) == 0.0);
	CHECK_FALSE(v.SetEM10GroupContactors(true));
}

TEST_CASE("EM10 - WG needs both controllers at zero and the supply can stay below PCF pickup")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	powerUp(v);
	v.pantographCircuit.SetSupplyVoltage(2200.0);
	v.SetMainCtrlPos(1);
	CHECK_FALSE(v.SetEM10GroupContactors(true));
	v.SetMainCtrlPos(0);
	REQUIRE(v.DirectionForward());
	CHECK_FALSE(v.SetEM10GroupContactors(true));
	CHECK_FALSE(v.MainSwitchCheck());
	REQUIRE(v.DirectionBackward());
	REQUIRE(v.SetEM10GroupContactors(true));
	REQUIRE(v.DirectionForward());
	REQUIRE(v.IncMainCtrl(14));
	CHECK(step(v, 10.0) == 0.0);
	CHECK_FALSE(v.EM10Switchgear().Status().bypass);
	CHECK(v.ShowCurrent(1) == 0.0);
	CHECK_FALSE(v.DirectionForward());
}

TEST_CASE("EM10 - NK selects the physical motor pairs from either desk")
{
	for (int const desk : {1, -1})
	{
		for (int const direction : {1, -1})
		{
			physics::Vehicle v{0.0, "em10", "test", desk};
			powerUp(v);
			v.CabActive = desk;
			REQUIRE(v.SetEM10GroupContactors(true));
			step(v, 1.0);
			for (int position = 1; position <= 4; ++position)
			{
				CAPTURE(desk);
				CAPTURE(direction);
				CAPTURE(position);
				REQUIRE((direction > 0 ? v.DirectionForward() : v.DirectionBackward()));
				CHECK(v.EM10Switchgear().Status().selector == direction * position);
				CHECK(v.DirAbsolute == desk * direction);
				REQUIRE(v.IncMainCtrl(7));
				auto const force{step(v, 3.0)};
				// NK programme, notes 11 and 15. NV zero leaves PA and TA coasting.
				auto const single{position >= 3};
				auto const first{(position == 4) == (desk == direction)};
				auto const both{position == 1};
				CHECK(v.ShowCurrent(1) == doctest::Approx(both || (single && first) ? 155.0 : 0.0));
				CHECK(v.ShowCurrent(2) == doctest::Approx(both || (single && !first) ? 155.0 : 0.0));
				CHECK((force * desk * direction > 0.0) == (position != 2));
				REQUIRE(v.DecMainCtrl(7));
				step(v);
			}
			CHECK_FALSE((direction > 0 ? v.DirectionForward() : v.DirectionBackward()));
		}
	}
}

TEST_CASE("EM10 - PBN checks speed and freewheeling current before changing direction")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v, "ChopperInductance=0.1");
	v.SetSpeedForTest(2.0);
	CHECK_FALSE(v.DirectionBackward());
	REQUIRE(v.DirectionForward()); // P1.2 to PA without reversing
	REQUIRE(v.DirectionBackward());
	v.SetSpeedForTest(1.99);
	REQUIRE(v.DirectionBackward());
	REQUIRE(v.DirectionForward());
	v.SetSpeedForTest(0.0);
	REQUIRE(v.IncMainCtrl(1));
	step(v, 1.0);
	REQUIRE(v.DecMainCtrl(1));
	step(v);
	REQUIRE(v.ShowCurrent(1) > 0.0);
	CHECK_FALSE(v.DirectionBackward());
	for (int i = 0; i < 250; ++i)
	{
		step(v);
	}
	REQUIRE(v.DirectionBackward());
	CHECK(v.DirActive == 0);
}

TEST_CASE("EM10 - snapshot restores the filter voltage, WG and NK together")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	powerUp(v);
	REQUIRE(v.SetEM10GroupContactors(true));
	step(v, 0.2);
	REQUIRE(v.DirectionBackward());
	REQUIRE(v.DirectionBackward());
	REQUIRE(v.DirectionBackward());
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	auto const initial{v.EM10Switchgear().Status().voltage};
	step(v, 2.0);
	REQUIRE(v.SetEM10GroupContactors(false));
	REQUIRE(v.DirectionForward());
	v.SnapshotLoad(saved);
	auto const &gear{v.EM10Switchgear().Status()};
	CHECK(gear.selector == -3);
	CHECK(gear.armed);
	CHECK_FALSE(gear.bypass);
	CHECK(gear.voltage == doctest::Approx(initial));
}

TEST_CASE("EM10 - NJH has a brake preparation stop and five discrete orders")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	v.SetSpeedForTest(15.0);
	REQUIRE(v.IncMainCtrl(1));
	CHECK_FALSE(v.IncDynamicBrakeLevel(1));
	REQUIRE(v.DecMainCtrl(1));
	REQUIRE(v.IncDynamicBrakeLevel(1)); // 0H
	CHECK(step(v) == 0.0);
	CHECK_FALSE(v.IncMainCtrl(1));
	CHECK_FALSE(v.DirectionForward());
	double previous{};
	for (int i = 1; i <= 5; ++i)
	{
		REQUIRE(v.IncDynamicBrakeLevel(1));
		auto const force{-step(v)};
		CHECK(force > previous);
		previous = force;
	}
	CHECK_FALSE(v.IncDynamicBrakeLevel(1));
	CHECK(previous == doctest::Approx(155000.0));
	CHECK(v.EM10Brake().supplement == 0.0);
	REQUIRE(v.DecDynamicBrakeLevel(6));
	CHECK(v.DynamicBrakeRatio() == 0.0);
	CHECK(step(v) == 0.0);
	CHECK(v.EM10Brake().sh[0]); // PPUL still held until zero current
	CHECK(v.ShowCurrent(1) == 0.0);
	CHECK(step(v) == 0.0);
	CHECK_FALSE(v.EM10Brake().sh[0]);
	REQUIRE(v.IncMainCtrl(1));
	CHECK(step(v, 1.0) > 0.0);
}

TEST_CASE("EM10 - SH and SHR follow the DTR speed and current limits")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	REQUIRE(v.DynamicBrakeLevelSet(1.0));
	auto const &ed{v.EM10Brake()};
	v.SetSpeedForTest(80.0);
	CHECK(step(v) == doctest::Approx(-15000.0));
	CHECK(ed.sh[0]);
	CHECK(ed.sh[1]);
	CHECK_FALSE(ed.parallel);
	CHECK(v.ShowCurrent(1) == -100.0);
	CHECK(v.ShowCurrent(2) == -100.0);
	CHECK(v.CatenaryCurrent() == 0.0);
	CHECK(v.brakes.electrodynamic.on);
	CHECK(v.ResistorsFlag);
	v.SetSpeedForTest(50.0);
	CHECK(step(v) == doctest::Approx(-24000.0));
	CHECK_FALSE(ed.parallel);
	CHECK(ed.field == 44.0);
	CHECK(v.brakes.electrodynamic.resistance == 16.0);
	v.SetSpeedForTest(49.99);
	CHECK(step(v) < -60000.0);
	CHECK(ed.parallel);
	CHECK(v.brakes.electrodynamic.resistance == 5.5);
	CHECK(v.Im == -250.0);
	v.SetSpeedForTest(21.0);
	step(v);
	CHECK(ed.armature == 250.0);
	CHECK(ed.field == 100.0);
	v.SetSpeedForTest(12.0);
	step(v);
	CHECK(ed.armature + ed.field == doctest::Approx(350.0));
	REQUIRE(v.DynamicBrakeLevelSet(2.0 / 6.0));
	v.SetSpeedForTest(33.0);
	step(v);
	CHECK(ed.armature == 160.0);
	CHECK(ed.field == 40.0);
	v.SetSpeedForTest(8.0);
	CHECK(step(v) == doctest::Approx(-58000.0));
	CHECK(ed.armature + ed.field == doctest::Approx(200.0));
	v.SetSpeedForTest(-2.0);
	CHECK(v.DynamicBrakeAvailable());
	CHECK(step(v) > 0.0); // opposing rollback, independently of NK
	CHECK(ed.supplement > 0.0);
	v.SetSpeedForTest(-1.99);
	CHECK_FALSE(v.DynamicBrakeAvailable());
	CHECK(step(v) == 0.0);
	CHECK_FALSE(v.brakes.electrodynamic.on);
	CHECK(ed.supplement == doctest::Approx(58.0 / 155.0));
}

TEST_CASE("EM10 - a single group brakes only its own axles and resumes after a snapshot")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	REQUIRE(v.DirectionForward());
	REQUIRE(v.DirectionForward()); // P2
	v.SetSpeedForTest(-15.0);
	REQUIRE(v.DynamicBrakeLevelSet(1.0));
	CHECK(step(v) == doctest::Approx(77500.0));
	CHECK(v.ShowCurrent(1) == 0.0);
	auto const current{v.ShowCurrent(2)};
	CHECK(current < 0.0);
	CHECK(v.EM10Brake().supplement == doctest::Approx(0.5));
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	REQUIRE(v.DynamicBrakeLevelSet(0.0));
	step(v);
	step(v);
	v.SnapshotLoad(saved);
	CHECK(v.ShowCurrent(2) == doctest::Approx(current));
	CHECK(step(v) == doctest::Approx(77500.0));
	v.lineBreaker.Open();
	CHECK(step(v) == 0.0);
	CHECK(v.EM10Brake().supplement == 1.0);
	CHECK(v.ShowCurrent(2) == 0.0);
	CHECK(v.CatenaryCurrent() == 0.0);
}

TEST_CASE("EM10 - SH waits for the last motoring current to die away")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v, "ChopperInductance=0.5");
	v.SetSpeedForTest(10.0);
	REQUIRE(v.IncMainCtrl(7));
	REQUIRE(step(v, 3.0) > 0.0);
	REQUIRE(v.DecMainCtrl(7));
	REQUIRE(v.DynamicBrakeLevelSet(1.0));
	step(v);
	CHECK(v.ShowCurrent(1) > 0.0);
	CHECK_FALSE(v.EM10Brake().sh[0]);
	for (int i = 0; i < 250 && !v.EM10Brake().sh[0]; ++i)
	{
		step(v);
	}
	CHECK(v.EM10Brake().sh[0]);
	CHECK(v.ShowCurrent(1) < 0.0);
	CHECK(v.EM10Circuit()->Branches()[0].current == 0.0);
}

TEST_CASE("EM10 - NJH and the train valve each bring in ED and hand back to air at a stop")
{
	auto fixture{em10Fixture()};
	fixture.set("Brake", "BrakeValve", "EStED");
	test::vehicle loco{fixture, 0.0, "test", 1};
	auto const driver{test::driving(loco)};
	test::track const track{.friction = 0.3, .voltage = test::catenary_3kv, .name = "EM10"};
	REQUIRE(test::start_up(driver, track));
	test::release_brakes(driver.cab);
	test::drive(driver, track, 30.0);
	REQUIRE(loco->DirectionBackward());
	REQUIRE(loco->SetEM10GroupContactors(true));
	REQUIRE(loco->DirectionForward());
	loco->SetSpeedForTest(40.0);
	SUBCASE("NJH leaves the brake pipe charged")
	{
		REQUIRE(loco->DynamicBrakeLevelSet(1.0));
		test::drive(driver, track, 1.0);
		CHECK(loco->EM10Brake().supplement > 0.0);
		CHECK(loco->brakePipe.Pressure() > 4.8);
	}
	SUBCASE("train valve with NJH at zero")
	{
		loco->BrakeLevelSet(loco->brakes.driverValve->GetPos(bh_MB) + 1.0);
		test::drive(driver, track, 5.0);
		CHECK(loco->brakes.distributor->GetEDBCP() > 0.25);
		CHECK(loco->EM10Brake().supplement == 0.0);
	}
	CHECK(loco->Vel < 40.0);
	CHECK(loco->brakes.electrodynamic.on);
	CHECK(loco->ShowCurrent(1) < 0.0);
	test::drive(driver, track, 45.0);
	CHECK(loco->Vel == doctest::Approx(0.0));
	CHECK_FALSE(loco->brakes.electrodynamic.on);
	CHECK(loco->brakes.cylinderPressure > 0.25);
}

TEST_CASE("EM10 - 0H inhibits WS and WG, repeated steps reach both physical stops")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	powerUp(v);
	REQUIRE(v.IncDynamicBrakeLevel(1));
	CHECK_FALSE(v.MainSwitchCheck());
	CHECK_FALSE(v.SetEM10GroupContactors(true));
	for (int i = 0; i < 5; ++i)
	{
		REQUIRE(v.IncDynamicBrakeLevel(1));
	}
	CHECK(v.DynamicBrakeRatio() == 1.0);
	for (int i = 0; i < 6; ++i)
	{
		REQUIRE(v.DecDynamicBrakeLevel(1));
	}
	CHECK(v.DynamicBrakeRatio() == 0.0);
	CHECK_FALSE(v.DecDynamicBrakeLevel(1));
	REQUIRE(v.SetEM10GroupContactors(true));
}

TEST_CASE("EM10 - impossible ED snapshot currents and force are rejected together")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	v.SetSpeedForTest(20.0);
	REQUIRE(v.DynamicBrakeLevelSet(1.0));
	REQUIRE(step(v) < 0.0);
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	saved.set_numbers("em10ed", std::array{1., 0., 1., 251., 100., 155000., 0.5});
	v.SnapshotLoad(saved);
	CHECK_FALSE(v.EM10Brake().sh[0]);
	CHECK(v.EM10Brake().armature == 0.0);
	CHECK(v.EM10Brake().force == 0.0);
	CHECK(step(v) < 0.0);
}

TEST_CASE("EM10 - WSLA maps every axle to its PT in either direction and ignores underspeed in traction")
{
	for (int const direction : {1, -1})
	{
		for (std::size_t axle = 0; axle < 4; ++axle)
		{
			CAPTURE(direction);
			CAPTURE(axle);
			physics::Vehicle v{0.0, "em10", "test", 1};
			prepare(v);
			if (direction < 0)
			{
				REQUIRE(v.DirectionBackward());
				REQUIRE(v.DirectionBackward());
			}
			v.SetSpeedForTest(10.0 * direction);
			REQUIRE(v.IncMainCtrl(14));
			v.WheelsetsForTest().config.enabled = true;
			step(v, 6.0);
			std::array<double, 4> slips{};
			slips[axle] = -0.5 * direction;
			v.WheelsetsForTest().RestoreSlips(slips);
			step(v);
			auto const &groups{v.EM10Circuit()->Branches()};
			CHECK_FALSE(groups[axle / 2].slipping);
			slips[axle] *= -1.0;
			v.WheelsetsForTest().RestoreSlips(slips);
			step(v, 0.1);
			CHECK(groups[axle / 2].slipping);
			CHECK(groups[axle / 2].current == doctest::Approx(248.0));
			CHECK(groups[1 - axle / 2].current == doctest::Approx(310.0));
			CHECK_FALSE(groups[1 - axle / 2].slipping);
			CHECK(v.MainCtrlPos() == 14);
			CHECK(v.lineContactors.IsClosed());
		}
	}
}

TEST_CASE("EM10 - PCB releases on recovery without cancelling the driver's sanding")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	v.Sand = 1.0;
	REQUIRE(v.IncMainCtrl(14));
	step(v, 6.0);
	v.WheelsetsForTest().config.enabled = true;
	v.WheelsetsForTest().RestoreSlips(std::array{0., 0.6, 0., 0.6});
	step(v);
	CHECK(v.SandDoseAuto);
	CHECK(v.SandDose());
	REQUIRE(v.SandboxManual(true));
	v.WheelsetsForTest().Reset();
	step(v);
	CHECK_FALSE(v.SandDoseAuto);
	CHECK(v.SandDose());
	REQUIRE(v.SandboxManual(false));
	CHECK_FALSE(v.SandDose());
	v.WheelsetsForTest().RestoreSlips(std::array{0., 0.6, 0., 0.6});
	REQUIRE(v.SandboxAutoAllow(false));
	step(v);
	CHECK_FALSE(v.SandDose());
	CHECK(v.EM10Circuit()->Branches()[0].slipping);
	REQUIRE(v.SandboxAutoAllow(true));
	step(v);
	CHECK(v.SandDose());
	v.lineBreaker.Open();
	step(v);
	CHECK_FALSE(v.SandDose());
	CHECK_FALSE(v.EM10Circuit()->Branches()[0].slipping);
}

TEST_CASE("EM10 - a slide under ED asks for sand and leaves SH closed")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	v.Sand = 1.0;
	v.SetSpeedForTest(-20.0);
	REQUIRE(v.DynamicBrakeLevelSet(1.0));
	v.WheelsetsForTest().config.enabled = true;
	v.WheelsetsForTest().RestoreSlips(std::array{0., 0., 0.5, 0.});
	CHECK(step(v) > 0.0);
	CHECK(v.EM10Brake().sh[1]);
	CHECK(v.SandDose());
	CHECK_FALSE(v.EM10Circuit()->Branches()[1].slipping);
	v.WheelsetsForTest().Reset();
	step(v);
	CHECK_FALSE(v.SandDose());
}

TEST_CASE("EM10 - a snapshot retains the active PT in the CBL hysteresis band")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	REQUIRE(v.IncMainCtrl(14));
	step(v, 6.0);
	v.WheelsetsForTest().config.enabled = true;
	v.WheelsetsForTest().RestoreSlips(std::array{0., 0., 0.4, 0.});
	step(v);
	v.WheelsetsForTest().RestoreSlips(std::array{0.2, 0., 0.2, 0.});
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	step(v);
	auto const expected{v.ShowCurrent(2)};
	v.WheelsetsForTest().Reset();
	step(v);
	v.SnapshotLoad(saved);
	step(v);
	CHECK(v.ShowCurrent(2) == doctest::Approx(expected));
	CHECK(v.ShowCurrent(1) == doctest::Approx(310.0));
	CHECK(v.EM10Circuit()->Branches()[1].slipping);
	saved.set_numbers("em10slip", std::array{1.0, 0.5});
	v.SnapshotLoad(saved);
	CHECK_FALSE(v.EM10Circuit()->Branches()[0].slipping);
	CHECK_FALSE(v.EM10Circuit()->Branches()[1].slipping);
}

TEST_CASE("EM10 - a slippery section brings in CBL and dry rail restores the requested current")
{
	for (bool const polach : {true, false})
	{
		for (bool const automatic : {true, false})
		{
			CAPTURE(polach);
			CAPTURE(automatic);
			auto fixture{em10Fixture()};
			if (polach)
			{
				fixture.set("Wheels", "AdhesionModel", "Polach");
			}
			fixture.set("Param", "AutoSand", automatic ? "Yes" : "No");
			test::vehicle loco{fixture, 0.0, "test", 1};
			auto const driver{test::driving(loco)};
			test::track const dry{.friction = 0.25, .voltage = test::catenary_3kv, .name = "dry"};
			test::track const wet{.friction = 0.02, .voltage = test::catenary_3kv, .name = "wet"};
			REQUIRE(test::start_up(driver, dry));
			test::release_brakes(driver.cab);
			test::drive(driver, dry, 30.0);
			REQUIRE(loco->DirectionBackward());
			REQUIRE(loco->SetEM10GroupContactors(true));
			REQUIRE(loco->DirectionForward());
			REQUIRE(loco->IncMainCtrl(7));
			test::drive(driver, dry, 5.0);
			REQUIRE(loco->Vel > 1.0);
			auto const &groups{loco->EM10Circuit()->Branches()};
			REQUIRE(groups[0].reference == doctest::Approx(155.0));
			bool reduced{};
			bool sanded{};
			for (int i = 0; i < 300; ++i)
			{
				loco.step(wet);
				reduced |= groups[0].slipping && groups[0].reference < 155.0;
				sanded |= loco->SandDose();
			}
			CHECK(reduced);
			CHECK(sanded == automatic);
			test::drive(driver, dry, 5.0);
			CHECK_FALSE(loco->SandDose());
			CHECK_FALSE(groups[0].slipping);
			CHECK_FALSE(groups[1].slipping);
			CHECK(groups[0].reference == doctest::Approx(155.0));
			CHECK(groups[1].reference == doctest::Approx(155.0));
			CHECK(loco->MainCtrlPos() == 7);
		}
	}
}

TEST_CASE("EM10 - only a powered pair requests wheelspin control even with empty sand boxes")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	REQUIRE(v.DirectionForward());
	REQUIRE(v.DirectionForward()); // P2 only
	REQUIRE(v.IncMainCtrl(14));
	step(v, 6.0);
	auto const &groups{v.EM10Circuit()->Branches()};
	v.WheelsetsForTest().config.enabled = true;
	v.WheelsetsForTest().RestoreSlips(std::array{1., 0., 0., 0.});
	step(v);
	CHECK_FALSE(groups[0].slipping);
	CHECK(groups[1].current == doctest::Approx(310.0));
	v.WheelsetsForTest().RestoreSlips(std::array{1., 0., 1., 0.});
	step(v);
	CHECK(groups[1].slipping);
	CHECK(groups[1].current < 310.0);
	CHECK_FALSE(v.SandDose());
	REQUIRE(v.DecMainCtrl(14));
	step(v);
	CHECK_FALSE(groups[1].slipping);
	CHECK(groups[1].reference == 0.0);
}

namespace
{
void setNV(physics::Vehicle &v, double const speed)
{
	for (int i = 0; i < 20 && v.SpeedCtrlValue != speed; ++i)
	{
		if (v.SpeedCtrlValue < speed)
		{
			v.SpeedCtrlInc();
		}
		else
		{
			v.SpeedCtrlDec();
		}
	}
	REQUIRE(v.SpeedCtrlValue == speed);
}
} // namespace

TEST_CASE("EM10 - NV follows the twenty contact positions independently of NK")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	powerUp(v);
	constexpr std::array speeds{0, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20, 30, 40, 50, 60, 70, 80};
	for (int const speed : speeds)
	{
		CHECK(v.SpeedCtrlValue == speed);
		v.SpeedCtrlInc();
	}
	for (auto it = speeds.rbegin(); it != speeds.rend(); ++it)
	{
		CHECK(v.SpeedCtrlValue == *it);
		v.SpeedCtrlDec();
	}
	CHECK(v.SpeedCtrlValue == 0.0);
	setNV(v, 20);
	REQUIRE(v.SetEM10GroupContactors(true));
	step(v, 1.0);
	REQUIRE(v.DirectionForward());
	REQUIRE(v.IncMainCtrl(7));
	v.SetSpeedForTest(25.0);
	CHECK(step(v, 3.0) > 0.0); // manual P1.2 ignores NV
	CHECK_FALSE(v.IsSpeedCtrlEngaged());
	REQUIRE(v.DecMainCtrl(7));
	step(v);
	REQUIRE(v.DirectionForward());
	CHECK(step(v) == 0.0);
	CHECK_FALSE(v.IsSpeedCtrlEngaged());
	CHECK_FALSE(v.SpeedCtrlSwitch(true));
	CHECK(v.SpeedCtrlValue == 20.0);
}

TEST_CASE("EM10 - PA and TA respect NJH in both traction and ED, zero coasts")
{
	for (int const direction : {1, -1})
	{
		CAPTURE(direction);
		physics::Vehicle v{0.0, "em10", "test", 1};
		prepare(v);
		if (direction > 0)
		{
			REQUIRE(v.DirectionForward());
		}
		else
		{
			REQUIRE(v.DirectionBackward());
			REQUIRE(v.DirectionBackward());
			REQUIRE(v.DirectionBackward());
		}
		REQUIRE(v.IncMainCtrl(7));
		CHECK(step(v) == 0.0); // NV at zero
		setNV(v, 20);
		CHECK(direction * step(v, 3.0) > 0.0);
		CHECK(v.IsSpeedCtrlEngaged());
		CHECK(v.ShowCurrent(1) == doctest::Approx(155.0));
		CHECK(v.ShowCurrent(2) == doctest::Approx(155.0));
		v.SetSpeedForTest(19.0 * direction);
		CHECK(direction * step(v) > 0.0);
		CHECK(v.ShowCurrent(1) < 155.0);
		v.SetSpeedForTest(25.0 * direction);
		CHECK(direction * step(v) < 0.0);
		CHECK(v.brakes.electrodynamic.on);
		CHECK(v.EM10Brake().armature <= 155.0);
		CHECK(v.EM10Brake().supplement == 0.0);
		CHECK(v.EM10Circuit()->Branches()[0].current == 0.0);
		CHECK(v.CatenaryCurrent() == 0.0);
		REQUIRE(v.DecMainCtrl(6));
		CHECK(direction * step(v) < 0.0);
		CHECK(v.EM10Brake().armature <= 310.0 / 14);
		REQUIRE(v.DecMainCtrl(1));
		CHECK(step(v) == 0.0);
		CHECK_FALSE(v.IsSpeedCtrlEngaged());
		CHECK_FALSE(v.brakes.electrodynamic.on);
		CHECK(v.SpeedCtrlValue == 20.0);
		CHECK(v.lineContactors.IsClosed());
	}
}

TEST_CASE("EM10 - UPZ releases for the driver and for loss of supply")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	REQUIRE(v.DirectionForward());
	setNV(v, 10);
	REQUIRE(v.IncMainCtrl(14));
	v.SetSpeedForTest(20.0);
	REQUIRE(step(v) < 0.0);
	SUBCASE("PHS pressure switch")
	{
		v.brakes.cylinderPressure = 1.46;
		CHECK(step(v) == 0.0);
		CHECK_FALSE(v.IsSpeedCtrlEngaged());
		v.brakes.cylinderPressure = 1.45;
		CHECK(step(v) < 0.0);
		CHECK(v.IsSpeedCtrlEngaged());
	}
	SUBCASE("independent air brake")
	{
		REQUIRE(v.IncLocalBrakeLevel(1.0f));
		CHECK(step(v) == 0.0);
		CHECK_FALSE(v.IsSpeedCtrlEngaged());
	}
	SUBCASE("driver ED takes over")
	{
		REQUIRE(v.DecMainCtrl(14));
		REQUIRE(v.DynamicBrakeLevelSet(1.0));
		CHECK(step(v) < 0.0);
		CHECK_FALSE(v.IsSpeedCtrlEngaged());
		CHECK(v.EM10Brake().supplement > 0.0);
	}
	SUBCASE("loss of WS cannot request air via UPZ")
	{
		v.lineBreaker.Open();
		CHECK(step(v) == 0.0);
		CHECK_FALSE(v.IsSpeedCtrlEngaged());
		CHECK(v.EM10Brake().supplement == 0.0);
	}
	SUBCASE("NV returns to zero")
	{
		setNV(v, 0);
		CHECK(step(v) == 0.0);
		CHECK_FALSE(v.IsSpeedCtrlEngaged());
	}
	SUBCASE("desk released")
	{
		REQUIRE(v.CabDeactivisation(true));
		CHECK(v.SpeedCtrlValue == 0.0);
		CHECK_FALSE(v.IsSpeedCtrlEngaged());
		v.SpeedCtrlInc();
		CHECK(v.SpeedCtrlValue == 0.0);
	}
}

TEST_CASE("EM10 - UPZ resumes its speed error integral and rejects invalid settings")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	REQUIRE(v.DirectionForward());
	setNV(v, 10);
	REQUIRE(v.IncMainCtrl(14));
	v.SetSpeedForTest(9.5);
	step(v, 2.0);
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	REQUIRE(saved.value("em10upz", 0.0) > 0.0);
	auto const expected{step(v)};
	setNV(v, 60);
	step(v, 3.0);
	v.SnapshotLoad(saved);
	CHECK(v.SpeedCtrlValue == 10.0);
	CHECK(step(v) == doctest::Approx(expected));
	saved.set("em10upz", 2.0);
	v.SnapshotLoad(saved);
	v.SetSpeedForTest(10.0);
	CHECK(step(v) == 0.0);
	saved.set("speedctrl", 9.0);
	saved.set("speedctrlstate", 9); // cruise active with train brake intervention
	v.SnapshotLoad(saved);
	CHECK_FALSE(v.IsSpeedCtrlEngaged());
	CHECK_FALSE(v.SpeedCtrlUnit.BrakeIntervention);
	CHECK(v.SpeedCtrlValue == 0.0);
	CHECK(step(v) == 0.0);
}

TEST_CASE("EM10 - UPZ does not wind up during a long start or wheelspin")
{
	physics::em10::SpeedRegulator regulator;
	CHECK(regulator.Update(60.0, 20.0, 0.0, 155.0, false).current == 155.0);
	CHECK(regulator.Integral() == 0.0);
	regulator.Update(2.0, 20.0, 19.5, 155.0, false);
	auto const holding{regulator.Integral()};
	REQUIRE(holding > 0.0);
	regulator.Update(5.0, 20.0, 19.5, 155.0, true);
	CHECK(regulator.Integral() == holding);
	REQUIRE(regulator.Restore(0.9));
	CHECK(regulator.Update(0.01, 20.0, 21.5, 310.0, false).brake > 0.0);
	CHECK(regulator.Integral() == 0.0);
}

TEST_CASE("EM10 - UPZ regulates a complete vehicle from a start and after lowering NV")
{
	auto fixture{em10Fixture()};
	fixture.set("Wheels", "AdhesionModel", "Polach");
	test::vehicle loco{fixture, 0.0, "test", 1};
	auto const driver{test::driving(loco)};
	test::track const dry{.friction = 0.25, .voltage = test::catenary_3kv, .name = "UPZ"};
	REQUIRE(test::start_up(driver, dry));
	test::release_brakes(driver.cab);
	test::drive(driver, dry, 30.0);
	REQUIRE(loco->DirectionBackward());
	REQUIRE(loco->SetEM10GroupContactors(true));
	REQUIRE(loco->DirectionForward());
	REQUIRE(loco->DirectionForward());
	setNV(driver.cab, 20);
	REQUIRE(loco->IncMainCtrl(7));
	test::drive(driver, dry, 1.0);
	REQUIRE(loco->IsSpeedCtrlEngaged());
	CHECK(loco->ShowCurrent(1) > 0.0);
	test::drive(driver, dry, 44.0);
	CHECK(loco->IsSpeedCtrlEngaged());
	CHECK(std::abs(loco->Vel - 20.0) < 0.25);
	setNV(driver.cab, 8);
	test::drive(driver, dry, 1.0);
	CHECK(loco->brakes.electrodynamic.on);
	CHECK(loco->brakes.cylinderPressure < 0.05);
	CHECK(loco->EM10Brake().supplement == 0.0);
	test::drive(driver, dry, 44.0);
	CHECK(std::abs(loco->Vel - 8.0) < 0.25);
	CHECK(loco->MainCtrlPos() == 7);
	loco->BrakeLevelSet(loco->brakes.driverValve->GetPos(bh_MB) + 1.0);
	test::drive(driver, dry, 0.5);
	CHECK_FALSE(loco->IsSpeedCtrlEngaged());
	CHECK(loco->ShowCurrent(1) == 0.0);
}

TEST_CASE("EM10 - WS watches the line, PN and NUL watch individual branches")
{
	using Gear = physics::em10::Switchgear;
	Gear gear;
	CHECK_FALSE(gear.CheckOvercurrent({310.0, 310.0}, 799.9));
	CHECK(gear.CheckOvercurrent({0.0, 0.0}, 800.0));
	CHECK_FALSE(gear.Overload());
	CHECK_FALSE(gear.CheckOvercurrent({399.9, 0.0}, 0.0));
	CHECK(gear.CheckOvercurrent({400.0, 449.9}, 0.0));
	CHECK(gear.Status().nul);
	CHECK_FALSE(gear.Status().pn[0]);
	CHECK_FALSE(gear.Status().pn[1]);
	CHECK_FALSE(gear.ResetOvercurrent(false, {true, true}));
	CHECK(gear.ResetOvercurrent(true, {}));
	CHECK(gear.CheckOvercurrent({450.0, 450.0}, 0.0));
	CHECK(gear.ResetOvercurrent(true, {}));
	CHECK_FALSE(gear.SetGroups(true, true));
	CHECK(gear.ResetOvercurrent(false, {true, false}));
	CHECK_FALSE(gear.Status().pn[0]);
	CHECK(gear.Status().pn[1]);
	CHECK(gear.ResetOvercurrent(false, {true, true}));
	CHECK(gear.SetGroups(true, true));
}

TEST_CASE("EM10 - a missed pulse drops WS and PN keeps only its pair isolated after NUL reset")
{
	for (auto const fault : {EquipmentFault::tractionPulse1, EquipmentFault::tractionPulse2})
	{
		auto const first{fault == EquipmentFault::tractionPulse1};
		CAPTURE(first);
		physics::Vehicle v{0.0, "em10", "test", 1};
		prepare(v);
		v.lowVoltage.Set110vAvailableForTest(true);
		REQUIRE(v.IncMainCtrl(14));
		REQUIRE(step(v, 6.0) > 0.0);
		REQUIRE(v.ShowCurrent(1) == doctest::Approx(310.0));
		REQUIRE(v.ShowCurrent(2) == doctest::Approx(310.0));
		v.SetEquipmentFaults(fault);
		CHECK(step(v) == 0.0);
		auto const &gear{v.EM10Switchgear().Status()};
		CHECK(gear.nul);
		CHECK(gear.pn[0] == first);
		CHECK(gear.pn[1] == !first);
		CHECK_FALSE(gear.bypass);
		CHECK_FALSE(gear.armed);
		CHECK_FALSE(v.lineBreaker.IsClosed());
		CHECK_FALSE(v.lineContactors.IsClosed());
		CHECK(v.FuseFlagCheck());
		CHECK_FALSE(v.FuseFlag);
		CHECK(v.CatenaryCurrent() == 0.0);
		CHECK_FALSE(v.UniversalResetButton(0));
		REQUIRE(v.DecMainCtrl(14));
		CHECK_FALSE(v.UniversalResetButton(0));
		REQUIRE(v.DirectionBackward());
		v.LastSwitchingTime = v.CtrlDelay + 1.0;
		CHECK_FALSE(v.MainSwitch(true));
		v.lowVoltage.Set110vAvailableForTest(false);
		v.lowVoltage.Set24vAvailableForTest(false);
		CHECK_FALSE(v.UniversalResetButton(0));
		v.lowVoltage.Set110vAvailableForTest(true);
		CHECK_FALSE(v.FuseOn());
		REQUIRE(v.UniversalResetButton(0));
		CHECK_FALSE(gear.nul);
		CHECK(v.FuseFlagCheck());
		REQUIRE(v.MainSwitch(true));
		step(v, 1.0);
		CHECK_FALSE(gear.armed);
		REQUIRE(v.SetEM10GroupContactors(true));
		REQUIRE(v.DirectionForward());
		REQUIRE(v.IncMainCtrl(7));
		CHECK(step(v, 3.0) > 0.0);
		CHECK(v.ShowCurrent(first ? 1 : 2) == 0.0);
		CHECK(v.ShowCurrent(first ? 2 : 1) == doctest::Approx(155.0));
		REQUIRE(v.DecMainCtrl(7));
		step(v);
		v.SetSpeedForTest(15.0);
		REQUIRE(v.DynamicBrakeLevelSet(1.0));
		CHECK(step(v) == doctest::Approx(-77500.0));
		CHECK(v.ShowCurrent(first ? 1 : 2) == 0.0);
		REQUIRE(v.DynamicBrakeLevelSet(0.0));
		v.SetSpeedForTest(0.0);
		step(v);
		step(v);
		REQUIRE(v.DirectionBackward());
		v.SetEquipmentFaults({});
		CHECK_FALSE(v.FuseOn()); // WG still latched
		REQUIRE(v.SetEM10GroupContactors(false));
		REQUIRE(v.FuseOn());
		CHECK_FALSE(v.FuseFlagCheck());
		CHECK_FALSE(gear.armed);
		REQUIRE(v.SetEM10GroupContactors(true));
		REQUIRE(v.DirectionForward());
		REQUIRE(v.IncMainCtrl(7));
		CHECK(step(v, 3.0) > 0.0);
		CHECK(v.ShowCurrent(1) == doctest::Approx(155.0));
		CHECK(v.ShowCurrent(2) == doctest::Approx(155.0));
	}
}

TEST_CASE("EM10 - a converter trip below PN drops UPZ without latching either motor relay")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	// One full pulse from near zero gives about 415 A with this test reactor.
	prepare(v, "ChopperInductance=0.06");
	REQUIRE(v.DirectionForward());
	setNV(v, 20.0);
	v.SetEquipmentFaults(EquipmentFault::tractionPulse2);
	CHECK(step(v) == 0.0); // no pulse at NJH zero
	CHECK(v.lineBreaker.IsClosed());
	REQUIRE(v.IncMainCtrl(14));
	CHECK(step(v) == 0.0);
	CHECK_FALSE(v.IsSpeedCtrlEngaged());
	CHECK_FALSE(v.lineBreaker.IsClosed());
	auto const &gear{v.EM10Switchgear().Status()};
	CHECK(gear.nul);
	CHECK_FALSE(gear.pn[0]);
	CHECK_FALSE(gear.pn[1]);
}

TEST_CASE("EM10 - a fault on an unselected group cannot trip WS")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	for (int i = 0; i < 3; ++i)
	{
		REQUIRE(v.DirectionForward());
	}
	v.SetEquipmentFaults(EquipmentFault::tractionPulse2);
	REQUIRE(v.IncMainCtrl(14));
	CHECK(step(v, 6.0) > 0.0);
	CHECK(v.lineBreaker.IsClosed());
	CHECK_FALSE(v.FuseFlagCheck());
	CHECK(v.ShowCurrent(2) == 0.0);
}

TEST_CASE("EM10 - WS can open on precharge alone without PN or NUL")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	powerUp(v, "FilterResistance=2 FilterCapacitance=0.005");
	CHECK(step(v, 0.001) == 0.0);
	CHECK_FALSE(v.lineBreaker.IsClosed());
	CHECK_FALSE(v.FuseFlagCheck());
	CHECK(v.CatenaryCurrent() == 0.0);
}

TEST_CASE("EM10 - protection latches survive a snapshot and cannot be bypassed by a malformed flag")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepare(v);
	REQUIRE(v.IncMainCtrl(1));
	v.SetEquipmentFaults(EquipmentFault::tractionPulse2);
	step(v);
	v.SetEquipmentFaults({});
	REQUIRE(v.DecMainCtrl(1));
	REQUIRE(v.DirectionBackward());
	v.lowVoltage.Set110vAvailableForTest(true);
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	REQUIRE(v.FuseOn());
	CHECK(v.EM10Switchgear().Status().nul);
	REQUIRE(v.UniversalResetButton(0));
	CHECK_FALSE(v.FuseFlagCheck());
	v.SnapshotLoad(saved);
	auto const &gear{v.EM10Switchgear().Status()};
	CHECK(gear.nul);
	CHECK_FALSE(gear.pn[0]);
	CHECK(gear.pn[1]);
	saved.set_numbers("em10sg", std::array{0., 0., 0., 0., 0., 2., 0.});
	v.SnapshotLoad(saved);
	CHECK(gear.nul);
	CHECK(gear.pn[0]);
	CHECK(gear.pn[1]);
	CHECK_FALSE(v.lineBreaker.IsClosed());
	saved.set_numbers("em10sg", std::array{0., 0., 0., 0.});
	v.SnapshotLoad(saved);
	CHECK_FALSE(v.EM10Switchgear().Overload());
}

TEST_CASE("EM10 - a configured NUL button overrides the default and waits for current decay")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	REQUIRE(v.LoadFIZ_Text(definition("DCControl=Thyristor ChopperInductance=0.05") + "Switches: RelayResetButton2=256\n"));
	REQUIRE(v.CheckLocomotiveParameters(false, 1));
	v.CabActive = 1;
	v.lineBreaker.Close();
	v.protection.config.hasPressureSwitch = false;
	v.pantographCircuit.SetSupplyVoltage(3000.0);
	v.lowVoltage.Set110vAvailableForTest(true);
	REQUIRE(v.SetEM10GroupContactors(true));
	step(v, 1.0);
	REQUIRE(v.DirectionForward());
	REQUIRE(v.IncMainCtrl(14));
	step(v, 6.0);
	v.SetEquipmentFaults(EquipmentFault::tractionPulse1);
	step(v);
	REQUIRE(v.EM10Switchgear().Status().nul);
	CHECK(v.ShowCurrent(1) > 0.0);
	CHECK(v.ShowCurrent(1) < 310.0);
	CHECK(v.CatenaryCurrent() == 0.0);
	REQUIRE(v.DecMainCtrl(14));
	CHECK_FALSE(v.DirectionBackward());
	for (int i = 0; i < 200; ++i)
	{
		step(v);
	}
	REQUIRE(v.DirectionBackward());
	CHECK_FALSE(v.UniversalResetButton(0));
	CHECK(v.UniversalResetButton(1));
	CHECK(v.EM10Switchgear().Status().pn[0]);
}

TEST_CASE("EM10 - a complete vehicle can restart on PT1 after a PT2 trip")
{
	test::vehicle loco{em10Fixture(), 0.0, "test", 1};
	auto const driver{test::driving(loco)};
	test::track const dry{.friction = 0.25, .voltage = test::catenary_3kv, .name = "PN2"};
	REQUIRE(test::start_up(driver, dry));
	test::release_brakes(driver.cab);
	test::drive(driver, dry, 30.0);
	REQUIRE(loco->DirectionBackward());
	REQUIRE(loco->SetEM10GroupContactors(true));
	REQUIRE(loco->DirectionForward());
	loco->SetEquipmentFaults(EquipmentFaultSet::FromBits(0x80));
	REQUIRE(loco->IncMainCtrl(7));
	test::drive(driver, dry, 1.0);
	REQUIRE_FALSE(loco->lineBreaker.IsClosed());
	REQUIRE(loco->EM10Switchgear().Status().pn[1]);
	REQUIRE(loco->DecMainCtrl(7));
	REQUIRE(loco->DirectionBackward());
	CHECK_FALSE(loco->MainSwitch(true));
	REQUIRE(loco->UniversalResetButton(0));
	REQUIRE(test::start_up(driver, dry));
	REQUIRE(loco->DirectionBackward());
	CHECK_FALSE(loco->lineContactors.IsClosed());
	REQUIRE(loco->SetEM10GroupContactors(true));
	REQUIRE(loco->DirectionForward());
	REQUIRE(loco->IncMainCtrl(7));
	test::drive(driver, dry, 6.0);
	CHECK(loco->Vel > 1.0);
	CHECK(loco->ShowCurrent(1) == doctest::Approx(155.0));
	CHECK(loco->ShowCurrent(2) == 0.0);
	CHECK(loco->EM10Switchgear().Status().pn[1]);
}

namespace
{
using EM10Gear = physics::em10::Switchgear;

void prepareBlowers(physics::Vehicle &v)
{
	auto text{definition("DCControl=Thyristor MotorBlowersSpeed=-1300")};
	text.insert(text.size() - 1, " MotorBlowersStart=Manual LineContactorsInterlock=MotorBlowers");
	REQUIRE(v.LoadFIZ_Text(text));
	REQUIRE(v.CheckLocomotiveParameters(false, 1));
	v.CabActive = 1;
	v.lineBreaker.Close();
	v.protection.config.hasPressureSwitch = false;
	v.pantographCircuit.SetSupplyVoltage(3000.0);
	step(v, 1.0);
	REQUIRE(v.EM10Switchgear().config.motorBlowers);
}

void pulseBlowers(physics::Vehicle &v)
{
	REQUIRE(v.MotorBlowersSwitch(true, VehicleEnd::front));
	REQUIRE(v.MotorBlowersSwitch(false, VehicleEnd::front));
}
} // namespace

TEST_CASE("EM10 - a DSW pulse starts MW1 and MW2 in series and WG waits for parallel")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepareBlowers(v);
	auto const &gear{v.EM10Switchgear().Status()};
	CHECK_FALSE(v.SetEM10GroupContactors(true));
	pulseBlowers(v);
	v.MotorBlowersCheck(0.75);
	CHECK(gear.fans == EM10Gear::Fans::series);
	CHECK(v.MotorBlowers[VehicleEnd::front].is_active);
	CHECK(v.MotorBlowers[VehicleEnd::rear].is_active);
	CHECK_FALSE(v.SelectEM10Paw(EM10Gear::Paw::mw1));
	CHECK_FALSE(v.SetEM10GroupContactors(true));
	v.MotorBlowersCheck(0.25);
	CHECK(gear.fans == EM10Gear::Fans::parallel);
	REQUIRE(v.SetEM10GroupContactors(true));
	CHECK(gear.sg[0]);
	CHECK(gear.sg[1]);
	REQUIRE(v.MotorBlowersSwitchOff(true, VehicleEnd::front));
	REQUIRE(v.MotorBlowersSwitchOff(false, VehicleEnd::front));
	CHECK(gear.fans == EM10Gear::Fans::off);
	CHECK_FALSE(gear.armed);
	CHECK_FALSE(v.lineContactors.IsClosed());
	pulseBlowers(v);
	v.MotorBlowersCheck(1.0);
	CHECK_FALSE(gear.armed);
	REQUIRE(v.SetEM10GroupContactors(true));
	REQUIRE(v.MainSwitch(false));
	CHECK_FALSE(gear.armed);
	CHECK(gear.fans == EM10Gear::Fans::off);
	CHECK_FALSE(v.MotorBlowers[VehicleEnd::front].is_active);
}

TEST_CASE("EM10 - loss of line voltage drops MW and SG with the breaker held closed")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepareBlowers(v);
	v.lineBreaker.config.pantographsRequireIt = true;
	pulseBlowers(v);
	v.MotorBlowersCheck(1.0);
	REQUIRE(v.SetEM10GroupContactors(true));
	v.pantographCircuit.SetSupplyVoltage(0.0);
	step(v);
	auto const &gear{v.EM10Switchgear().Status()};
	REQUIRE(v.lineBreaker.IsClosed());
	CHECK_FALSE(gear.armed);
	CHECK_FALSE(v.MotorBlowers[VehicleEnd::front].is_active);
	CHECK_FALSE(v.MotorBlowers[VehicleEnd::rear].is_active);
	pulseBlowers(v);
	CHECK(gear.fans == EM10Gear::Fans::off);
	v.pantographCircuit.SetSupplyVoltage(3000.0);
	step(v, 1.0);
	v.MotorBlowersCheck(1.0);
	CHECK_FALSE(v.SetEM10GroupContactors(true));
	pulseBlowers(v);
	v.MotorBlowersCheck(1.0);
	CHECK_FALSE(gear.armed);
	CHECK(v.SetEM10GroupContactors(true));
}

TEST_CASE("EM10 - an open series circuit needs the correct PAW selection for an emergency start")
{
	for (auto const failed : VehicleEnds)
	{
		auto const first{failed == VehicleEnd::front};
		CAPTURE(first);
		physics::Vehicle v{0.0, "em10", "test", 1};
		prepareBlowers(v);
		pulseBlowers(v);
		v.MotorBlowersCheck(0.5);
		REQUIRE(v.ToggleEM10FanCutout(failed));
		auto const &gear{v.EM10Switchgear().Status()};
		CHECK(gear.fans == EM10Gear::Fans::off);
		CHECK(gear.seriesElapsed == 0.0);
		pulseBlowers(v);
		v.MotorBlowersCheck(2.0);
		CHECK_FALSE(v.SetEM10GroupContactors(true));
		REQUIRE(v.SelectEM10Paw(first ? EM10Gear::Paw::mw1 : EM10Gear::Paw::mw2));
		pulseBlowers(v);
		CHECK_FALSE(v.SetEM10GroupContactors(true));
		REQUIRE(v.SelectEM10Paw(first ? EM10Gear::Paw::mw2 : EM10Gear::Paw::mw1));
		pulseBlowers(v);
		CHECK_FALSE(v.MotorBlowers[failed].is_active);
		CHECK(v.MotorBlowers[Opposite(failed)].is_active);
		REQUIRE(v.SetEM10GroupContactors(true));
		REQUIRE(v.DirectionForward());
		REQUIRE(v.IncMainCtrl(7));
		CHECK(step(v, 3.0) > 0.0);
		CHECK(v.ShowCurrent(first ? 1 : 2) == 0.0);
		CHECK(v.ShowCurrent(first ? 2 : 1) == doctest::Approx(155.0));
	}
}

TEST_CASE("EM10 - losing MW1 in parallel drops SG1 only in traction and ED on either desk")
{
	for (int const desk : {1, -1})
	{
		physics::Vehicle v{0.0, "em10", "test", desk};
		prepareBlowers(v);
		v.CabActive = desk;
		pulseBlowers(v);
		v.MotorBlowersCheck(1.0);
		REQUIRE(v.SetEM10GroupContactors(true));
		REQUIRE(v.DirectionForward());
		REQUIRE(v.IncMainCtrl(7));
		auto const full{step(v, 3.0)};
		REQUIRE(v.ToggleEM10FanCutout(VehicleEnd::front));
		CHECK(step(v) == doctest::Approx(full / 2.0));
		CHECK(v.ShowCurrent(1) == 0.0);
		CHECK(v.ShowCurrent(2) == doctest::Approx(155.0));
		CHECK(v.lineBreaker.IsClosed());
		CHECK(v.lineContactors.IsClosed());
		CHECK_FALSE(v.FuseFlagCheck());
		REQUIRE(v.ToggleEM10FanCutout(VehicleEnd::front));
		v.MotorBlowersCheck(2.0);
		CHECK(step(v) == doctest::Approx(full / 2.0));
		REQUIRE(v.DecMainCtrl(7));
		step(v);
		v.SetSpeedForTest(15.0 * desk);
		REQUIRE(v.DynamicBrakeLevelSet(1.0));
		CHECK(step(v) == doctest::Approx(-77500.0 * desk));
		CHECK_FALSE(v.EM10Brake().sh[0]);
		CHECK(v.EM10Brake().sh[1]);
		CHECK(v.EM10Brake().supplement == doctest::Approx(0.5));
		REQUIRE(v.ToggleEM10FanCutout(VehicleEnd::rear));
		CHECK_FALSE(v.lineContactors.IsClosed());
		CHECK(step(v) == 0.0);
		CHECK(v.EM10Brake().supplement == 1.0);
	}
}

TEST_CASE("EM10 - OS is a physical disconnect independent of NK and the fan cutouts")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepareBlowers(v);
	CHECK_FALSE(v.ToggleEM10Disconnector(VehicleEnd::front));
	REQUIRE(v.MainSwitch(false));
	REQUIRE(v.ToggleEM10Disconnector(VehicleEnd::front));
	REQUIRE(v.ToggleEM10Disconnector(VehicleEnd::rear));
	v.lineBreaker.Close();
	step(v, 1.0);
	pulseBlowers(v);
	v.MotorBlowersCheck(1.0);
	CHECK_FALSE(v.SetEM10GroupContactors(true));
	REQUIRE(v.MainSwitch(false));
	REQUIRE(v.ToggleEM10Disconnector(VehicleEnd::rear));
	v.lineBreaker.Close();
	step(v, 1.0);
	pulseBlowers(v);
	v.MotorBlowersCheck(1.0);
	REQUIRE(v.SetEM10GroupContactors(true));
	REQUIRE(v.DirectionForward());
	REQUIRE(v.DirectionForward());
	REQUIRE(v.DirectionForward()); // P2
	REQUIRE(v.IncMainCtrl(7));
	CHECK(step(v, 3.0) > 0.0);
	CHECK(v.ShowCurrent(2) == doctest::Approx(155.0));
	REQUIRE(v.DecMainCtrl(7));
	step(v);
	REQUIRE(v.DirectionForward()); // P1 is disconnected
	REQUIRE(v.IncMainCtrl(7));
	CHECK(step(v, 3.0) == 0.0);
	v.SetSpeedForTest(15.0);
	CHECK_FALSE(v.DynamicBrakeAvailable());
}

TEST_CASE("EM10 - snapshots resume a fan transfer and reject a closed SG without cooling")
{
	physics::Vehicle v{0.0, "em10", "test", 1};
	prepareBlowers(v);
	pulseBlowers(v);
	v.MotorBlowersCheck(0.75);
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	v.MotorBlowersCheck(1.0);
	REQUIRE(v.SetEM10GroupContactors(true));
	v.SnapshotLoad(saved);
	auto const &gear{v.EM10Switchgear().Status()};
	CHECK(gear.fans == EM10Gear::Fans::series);
	CHECK_FALSE(gear.armed);
	v.MotorBlowersCheck(0.25);
	REQUIRE(v.SetEM10GroupContactors(true));
	REQUIRE(v.ToggleEM10FanCutout(VehicleEnd::rear));
	simulation::snapshot::record partial;
	v.SnapshotSave(partial);
	v.MainSwitch(false);
	v.SnapshotLoad(partial);
	CHECK(gear.fans == EM10Gear::Fans::mw1);
	CHECK(gear.fanCutout[1]);
	CHECK(gear.sg[0]);
	CHECK_FALSE(gear.sg[1]);
	CHECK(v.lineContactors.IsClosed());
	partial.set_numbers("em10cool", std::array{0., 3., 0., 1., 1., 0., 0., 0., 1.});
	v.SnapshotLoad(partial);
	CHECK_FALSE(gear.armed);
	CHECK_FALSE(v.lineBreaker.IsClosed());
	CHECK_FALSE(v.lineContactors.IsClosed());
}

TEST_CASE("EM10 - full vehicle maintains UPZ on the ventilated pair after MW2 opens")
{
	auto fixture{em10Fixture()};
	fixture.set("Cntrl", "LineContactorsInterlock", "MotorBlowers").set("Cntrl", "MotorBlowersStart", "Manual");
	test::vehicle loco{fixture, 0.0, "test", 1};
	auto const driver{test::driving(loco)};
	test::track const dry{.friction = 0.25, .voltage = test::catenary_3kv, .name = "MW2"};
	REQUIRE(test::start_up(driver, dry));
	test::release_brakes(driver.cab);
	test::drive(driver, dry, 30.0);
	REQUIRE(loco->DirectionBackward());
	REQUIRE(loco->SetEM10GroupContactors(true));
	REQUIRE(loco->DirectionForward());
	REQUIRE(loco->DirectionForward());
	setNV(driver.cab, 20.0);
	REQUIRE(loco->IncMainCtrl(7));
	test::drive(driver, dry, 3.0);
	REQUIRE(loco->ShowCurrent(2) > 0.0);
	REQUIRE(loco->ToggleEM10FanCutout(VehicleEnd::rear));
	test::drive(driver, dry, 1.0);
	CHECK(loco->ShowCurrent(1) == doctest::Approx(155.0));
	CHECK(loco->ShowCurrent(2) == 0.0);
	test::drive(driver, dry, 42.0);
	CHECK(loco->IsSpeedCtrlEngaged());
	CHECK(std::abs(loco->Vel - 20.0) < 0.25);
	CHECK(loco->ShowCurrent(2) == 0.0);
}

namespace
{
void connectEM10(physics::Vehicle &lead, physics::Vehicle &second, VehicleEnd const end = VehicleEnd::front)
{
	auto const back{Opposite(*CabEnd(lead.CabOccupied()))};
	REQUIRE(lead.Attach(back, end, &second, Coupling::coupler | Coupling::control, true, false));
	REQUIRE(lead.CabActivisation(true));
	REQUIRE(lead.EM10Partner() == &second);
	REQUIRE(second.EM10Partner() == &lead);
	REQUIRE_FALSE(second.CabMaster());
}

void preparePair(physics::Vehicle &lead, physics::Vehicle &second)
{
	powerUp(lead);
	powerUp(second);
	connectEM10(lead, second);
	step(lead, 1.0);
	step(second, 1.0);
	REQUIRE(lead.SetEM10GroupContactors(true));
	REQUIRE(second.EM10Switchgear().Status().armed);
	REQUIRE(lead.DirectionForward());
}
} // namespace

TEST_CASE("EM10 - crossed jumpers transmit NK, WG and the leading NJH current in either orientation")
{
	for (int const desk : {1, -1})
	{
		for (auto const end : VehicleEnds)
		{
			for (int const direction : {1, -1})
			{
				auto const facing{end == VehicleEnd::front ? 1 : -1};
				CAPTURE(desk);
				CAPTURE(facing);
				CAPTURE(direction);
				physics::Vehicle lead{0.0, "em10", "I", desk};
				physics::Vehicle second{0.0, "em10", "II", 0};
				powerUp(lead, "NJHCurrents=20:40:60:80:100:120:140:160:180:200:220:240:260:280");
				powerUp(second);
				connectEM10(lead, second, end);
				step(lead, 1.0);
				step(second, 1.0);
				REQUIRE(lead.SetEM10GroupContactors(true));
				REQUIRE(second.CabActive == facing);
				for (int i = 1; i <= 4; ++i)
				{
					REQUIRE((direction == 1 ? lead.DirectionForward() : lead.DirectionBackward()));
					CHECK(second.EM10Switchgear().Status().selector == direction * i);
					CHECK(second.DirAbsolute == direction * facing);
				}
				REQUIRE(lead.IncMainCtrl(7));
				REQUIRE(second.MainCtrlPos() == 7);
				CHECK(step(lead, 3.0) * desk * direction > 0.0);
				CHECK(step(second, 3.0) * facing * direction > 0.0);
				CHECK(second.ShowCurrent(facing == direction ? 1 : 2) == doctest::Approx(140.0));
				CHECK(second.ShowCurrent(facing == direction ? 2 : 1) == 0.0);
				REQUIRE(lead.SetEM10GroupContactors(false));
				CHECK_FALSE(second.lineContactors.IsClosed());
				CHECK(step(second) == 0.0);
			}
		}
	}
}

TEST_CASE("EM10 - common DSW and DWW pulses respect the other locomotive's local PAW and cutouts")
{
	physics::Vehicle lead{0.0, "em10", "I", 1};
	physics::Vehicle second{0.0, "em10", "II", 0};
	prepareBlowers(lead);
	prepareBlowers(second);
	connectEM10(lead, second, VehicleEnd::rear);
	REQUIRE(second.ToggleEM10FanCutout(VehicleEnd::rear));
	REQUIRE(second.SelectEM10Paw(EM10Gear::Paw::mw1));
	pulseBlowers(lead);
	CHECK(lead.EM10Switchgear().Status().fans == EM10Gear::Fans::series);
	CHECK(second.EM10Switchgear().Status().fans == EM10Gear::Fans::mw1);
	lead.MotorBlowersCheck(1.0);
	REQUIRE(lead.SetEM10GroupContactors(true));
	REQUIRE(lead.DirectionForward());
	REQUIRE(lead.IncMainCtrl(7));
	CHECK(step(lead, 3.0) > 0.0);
	CHECK(step(second, 3.0) < 0.0);
	CHECK(second.ShowCurrent(1) == doctest::Approx(155.0));
	CHECK(second.ShowCurrent(2) == 0.0);
	CHECK(lead.ShowCurrent(2) == doctest::Approx(155.0));
	REQUIRE(lead.MotorBlowersSwitchOff(true, VehicleEnd::rear));
	REQUIRE(lead.MotorBlowersSwitchOff(false, VehicleEnd::rear));
	CHECK(second.EM10Switchgear().Status().fans == EM10Gear::Fans::off);
	CHECK_FALSE(second.lineContactors.IsClosed());
}

TEST_CASE("EM10 - the leading UPZ supplies the other CBL in traction and ED without make-up air")
{
	physics::Vehicle lead{0.0, "em10", "I", 1};
	physics::Vehicle second{0.0, "em10", "II", 0};
	preparePair(lead, second);
	REQUIRE(lead.DirectionForward());
	setNV(lead, 20.0);
	second.SpeedCtrlInc();
	CHECK(second.SpeedCtrlValue == 0.0);
	REQUIRE(lead.IncMainCtrl(7));
	lead.SetSpeedForTest(19.0);
	second.SetSpeedForTest(18.5);
	REQUIRE(step(lead, 3.0) > 0.0);
	REQUIRE(step(second, 3.0) > 0.0);
	CHECK(lead.IsSpeedCtrlEngaged());
	CHECK_FALSE(second.IsSpeedCtrlEngaged());
	CHECK(second.ShowCurrent(1) == doctest::Approx(lead.ShowCurrent(1)));
	CHECK(second.ShowCurrent(1) < 155.0);
	lead.SetSpeedForTest(25.0);
	second.SetSpeedForTest(25.0);
	CHECK(step(lead) < 0.0);
	CHECK(step(second) == doctest::Approx(lead.Ft()));
	CHECK(second.EM10Brake().armature == doctest::Approx(155.0));
	CHECK(second.EM10Brake().supplement == 0.0);
	REQUIRE(lead.DecMainCtrl(7));
	CHECK(step(second) == 0.0);
}

TEST_CASE("EM10 - manual H5 is shared and each locomotive blends its own shortfall")
{
	physics::Vehicle lead{0.0, "em10", "I", 1};
	physics::Vehicle second{0.0, "em10", "II", 0};
	preparePair(lead, second);
	lead.SetSpeedForTest(15.0);
	second.SetSpeedForTest(15.0);
	REQUIRE(lead.DynamicBrakeLevelSet(1.0));
	CHECK(second.DynamicBrakeRatio() == 1.0);
	CHECK(step(lead) == doctest::Approx(-155000.0));
	CHECK(step(second) == doctest::Approx(-155000.0));
	REQUIRE(second.MainSwitch(false, range_t::local));
	CHECK(step(second) == 0.0);
	CHECK(second.EM10Brake().supplement == 1.0);
	CHECK(step(lead) == doctest::Approx(-155000.0));
	CHECK(lead.EM10Brake().supplement == 0.0);
	REQUIRE(lead.DynamicBrakeLevelSet(0.0));
	step(second);
	CHECK(second.EM10Brake().supplement == 0.0);
}

TEST_CASE("EM10 - a PT2 trip on locomotive II leaves the first WS and SG alone")
{
	physics::Vehicle lead{0.0, "em10", "I", 1};
	physics::Vehicle second{0.0, "em10", "II", 0};
	preparePair(lead, second);
	REQUIRE(lead.IncMainCtrl(14));
	REQUIRE(step(lead, 6.0) > 0.0);
	REQUIRE(step(second, 6.0) > 0.0);
	second.SetEquipmentFaults(EquipmentFault::tractionPulse2);
	CHECK(step(second) == 0.0);
	CHECK_FALSE(second.lineBreaker.IsClosed());
	CHECK(lead.EM10Partner()->EM10Switchgear().Status().pn[1]);
	CHECK(lead.EM10Partner()->EM10Switchgear().Status().nul);
	CHECK_FALSE(lead.EM10Switchgear().Overload());
	CHECK(lead.lineBreaker.IsClosed());
	CHECK(lead.lineContactors.IsClosed());
	CHECK(step(lead) > 0.0);
	CHECK(lead.ShowCurrent(2) == doctest::Approx(310.0));
}

TEST_CASE("EM10 - a lost jumper or released desk clears the remote traction order")
{
	physics::Vehicle lead{0.0, "em10", "I", 1};
	physics::Vehicle second{0.0, "em10", "II", 0};
	preparePair(lead, second);
	REQUIRE(lead.IncMainCtrl(7));
	REQUIRE(step(second, 3.0) > 0.0);
	SUBCASE("only the control jumper is disconnected after restoring a save")
	{
		simulation::snapshot::record saved;
		second.SnapshotSave(saved);
		second.SnapshotLoad(saved);
		CHECK(step(second) > 0.0);
		REQUIRE(lead.Attach(VehicleEnd::rear, VehicleEnd::front, &second, Coupling::coupler, true, false));
		CHECK(lead.EM10Partner() == nullptr);
	}
	SUBCASE("the driver releases the cab")
	{
		REQUIRE(lead.CabDeactivisation(true));
		CHECK(lead.MainCtrlPos() == 0);
	}
	CHECK(step(second) == 0.0);
	CHECK(second.CabActive == 0);
	CHECK(second.DirAbsolute == 0);
	CHECK(second.MainCtrlPos() == 0);
	CHECK_FALSE(second.EM10Switchgear().Status().armed);
	CHECK_FALSE(second.lineContactors.IsClosed());
}

TEST_CASE("EM10 - a pair starts and accelerates together on a 3 kV track")
{
	test::consist train;
	auto fixture{em10Fixture()};
	fixture.set("Cntrl", "LineContactorsInterlock", "MotorBlowers").set("Cntrl", "MotorBlowersStart", "Manual");
	auto &lead{train.add(fixture, 1).physics()};
	auto const jumper{Coupling::coupler | Coupling::brakeHose | Coupling::mainHose | Coupling::control};
	auto &second{train.add(fixture, 0, jumper).physics()};
	// WDSP and the three-way cock are local on locomotive II.
	second.pantographAir.ConnectToMainReservoir(false);
	second.pantographAir.SwitchCompressor(true);
	auto const driver{test::driving(train)};
	test::track const dry{.friction = 0.25, .voltage = test::catenary_3kv, .name = "EM10 pair"};
	REQUIRE(test::start_up(driver, dry));
	test::release_brakes(lead);
	test::drive(driver, dry, 30.0);
	REQUIRE(lead.EM10Partner() == &second);
	REQUIRE(second.lineBreaker.IsClosed());
	REQUIRE(second.EM10Switchgear().VentilationReady());
	REQUIRE(lead.DirectionBackward());
	REQUIRE(lead.SetEM10GroupContactors(true));
	REQUIRE(second.lineContactors.IsClosed());
	REQUIRE(lead.DirectionForward());
	REQUIRE(lead.IncMainCtrl(7));
	test::drive(driver, dry, 5.0);
	CHECK(lead.ShowCurrent(1) == doctest::Approx(155.0));
	CHECK(second.ShowCurrent(1) == doctest::Approx(155.0));
	CHECK(lead.Vel > 1.0);
	CHECK(second.Vel > 1.0);
	REQUIRE(lead.DecMainCtrl(7));
	REQUIRE(lead.DirectionForward()); // PA
	setNV(lead, 20.0);
	REQUIRE(lead.IncMainCtrl(7));
	test::drive(driver, dry, 40.0);
	CHECK(lead.IsSpeedCtrlEngaged());
	CHECK_FALSE(second.IsSpeedCtrlEngaged());
	CHECK(std::abs(lead.Vel - 20.0) < 0.25);
	CHECK(std::abs(second.Vel - 20.0) < 0.25);
}

TEST_CASE("EM10 - a blocked reverser on II cannot produce traction in the wrong direction")
{
	physics::Vehicle lead{0.0, "em10", "I", 1};
	physics::Vehicle second{0.0, "em10", "II", 0};
	preparePair(lead, second);
	second.SetSpeedForTest(3.0);
	REQUIRE(lead.DirectionBackward());
	REQUIRE(lead.DirectionBackward());
	REQUIRE(lead.IncMainCtrl(7));
	CHECK(second.DirAbsolute == 1);
	CHECK(step(second, 3.0) == 0.0);
	CHECK(second.ShowCurrent(1) == 0.0);
	CHECK(step(lead, 3.0) < 0.0);
	REQUIRE(lead.DecMainCtrl(7));
	step(lead);
	second.SetSpeedForTest(0.0);
	REQUIRE(lead.DirectionForward());
	REQUIRE(lead.DirectionBackward());
	CHECK(second.DirAbsolute == -1);
	REQUIRE(lead.IncMainCtrl(7));
	CHECK(step(second, 3.0) < 0.0);
}

namespace
{
void prepareAuxiliaries(physics::Vehicle &v)
{
	auto text{definition("DCControl=Thyristor")};
	text.insert(text.find(" MaxVoltage="), " CollectorsNo=2");
	text += "Light: LMaxVoltage=110\nBrake: Vv=1 MinCP=7 MaxCP=8 CompressorSpeed=0.01\n";
	REQUIRE(v.LoadFIZ_Text(text));
	REQUIRE(v.CheckLocomotiveParameters(false, 1));
	v.CabActive = 1;
	v.lowVoltage.SwitchBattery(true);
	v.lowVoltage.SetSupply(110.0, false);
	v.pantographAir.SetForTest(4.7, true);
	v.pantographCircuit.SetSupplyVoltage(3000.0);
	v.LastSwitchingTime = v.CtrlDelay + 1.0;
	REQUIRE(v.MainSwitch(true, range_t::local));
	v.LastSwitchingTime = v.CtrlDelay + 1.0;
}

void reservoir(physics::Vehicle &v, double const pressure)
{
	v.air.Fill(pressure * v.air.config.mainReservoirVolume);
	v.air.UpdatePressure();
}
} // namespace

TEST_CASE("EM10 - BA carries the control circuit through MP run-up, PTP releases before SRP closes")
{
	physics::Vehicle v{0.0, "em10", "I", 1};
	prepareAuxiliaries(v);
	auto const &aux{v.EM10Auxiliaries()};
	v.lowVoltage.DrainBattery(16.0);
	REQUIRE(v.ConverterSwitch(true));
	v.ConverterCheck(2.5);
	CHECK(aux.StartingConverter());
	CHECK_FALSE(v.converter.IsRunning());
	CHECK(v.EM10ControlVoltage() == 94.0);
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	v.ConverterCheck(2.0);
	CHECK(aux.ResistorBypassed());
	v.SnapshotLoad(saved);
	CHECK(aux.StartingConverter());
	v.ConverterCheck(0.5);
	CHECK_FALSE(aux.StartingConverter());
	CHECK(v.converter.IsRunning());
	CHECK(v.EM10ControlVoltage() == 110.0);
	CHECK_FALSE(aux.ResistorBypassed());
	v.ConverterCheck(1.0);
	CHECK(aux.ResistorBypassed());
	REQUIRE(v.ConverterSwitch(false));
	v.ConverterCheck(0.01);
	CHECK_FALSE(aux.ResistorBypassed());
	CHECK(v.EM10ControlVoltage() == doctest::Approx(94.0));
	CHECK(v.lineBreaker.IsClosed());
	REQUIRE(v.ConverterSwitch(true));
	v.ConverterCheck(1.0);
	CHECK_FALSE(v.converter.IsRunning());
	REQUIRE(v.MainSwitch(false));
	CHECK(aux.Status().converterTime == 0.0);
}

TEST_CASE("EM10 - loss of both 110 V sources opens WS and inhibits pickup")
{
	physics::Vehicle v{0.0, "em10", "I", 1};
	prepareAuxiliaries(v);
	REQUIRE(v.ConverterSwitch(true));
	v.ConverterCheck(4.0);
	REQUIRE(v.lowVoltage.SwitchBattery(false));
	v.ConverterCheck(0.01);
	CHECK(v.EM10ControlVoltage() == 110.0);
	CHECK(v.lineBreaker.IsClosed());
	REQUIRE(v.ConverterSwitch(false));
	v.ConverterCheck(0.01);
	CHECK(v.EM10ControlVoltage() == 0.0);
	CHECK_FALSE(v.lineBreaker.IsClosed());
	v.LastSwitchingTime = v.CtrlDelay + 1.0;
	CHECK_FALSE(v.MainSwitch(true));
	REQUIRE(v.lowVoltage.SwitchBattery(true));
	CHECK(v.MainSwitch(true));
}

TEST_CASE("EM10 - MC uses the main circuit and its local PCC independently of MP")
{
	physics::Vehicle v{0.0, "em10", "I", 1};
	prepareAuxiliaries(v);
	REQUIRE_FALSE(v.converter.IsRunning());
	REQUIRE(v.CompressorSwitch(true));
	reservoir(v, 7.5);
	v.CompressorCheck(0.01);
	CHECK_FALSE(v.air.compressor.IsRunning());
	reservoir(v, 6.9);
	v.CompressorCheck(1.0);
	CHECK(v.air.compressor.IsRunning());
	CHECK(v.EM10Auxiliaries().StartingCompressor());
	CHECK(v.air.CompressedVolume() > 6.9);
	reservoir(v, 7.5);
	v.CompressorCheck(3.0);
	CHECK(v.air.compressor.IsRunning());
	CHECK_FALSE(v.EM10Auxiliaries().StartingCompressor());
	reservoir(v, 8.1);
	v.CompressorCheck(0.01);
	CHECK_FALSE(v.air.compressor.IsRunning());
	v.LastSwitchingTime = v.CtrlDelay + 1.0;
	reservoir(v, 7.5);
	v.CompressorCheck(0.01);
	CHECK_FALSE(v.air.compressor.IsRunning());
	reservoir(v, 6.9);
	v.CompressorCheck(0.01);
	CHECK(v.air.compressor.IsRunning());
	REQUIRE(v.MainSwitch(false));
	CHECK_FALSE(v.air.compressor.IsRunning());
}

TEST_CASE("EM10 - WDSP remains selected across the auxiliary pressure switch cycle")
{
	physics::Vehicle v{0.0, "em10", "I", 1};
	prepareAuxiliaries(v);
	auto &air{v.pantographAir};
	air.ConnectToMainReservoir(false);
	air.Empty();
	air.SwitchCompressor(true);
	physics::PantographAirSupply supply;
	supply.collectors = true;
	supply.lowVoltage = true;
	supply.minPressure = 3.5;
	supply.maxPressure = 5.0;
	air.Update(supply, 0.01);
	REQUIRE(air.IsCompressorRunning());
	for (int i = 0; i < 400 && air.IsCompressorRunning(); ++i)
	{
		air.Update(supply, 1.0);
	}
	CHECK_FALSE(air.IsCompressorRunning());
	CHECK(air.Pressure() > 4.5);
	CHECK(air.IsPressureSwitchPrimed());
	air.SetForTest(4.0, true);
	air.Update(supply, 0.01);
	CHECK_FALSE(air.IsCompressorRunning());
	air.Empty();
	air.Update(supply, 0.01);
	CHECK(air.IsCompressorRunning());
	supply.lowVoltage = false;
	air.Update(supply, 0.01);
	CHECK_FALSE(air.IsCompressorRunning());
	air.SwitchCompressor(false);
	supply.lowVoltage = true;
	air.Update(supply, 0.01);
	CHECK_FALSE(air.IsCompressorRunning());
}

TEST_CASE("EM10 - WS I and WS II use separate cab buttons and local PCPA interlocks")
{
	for (auto const end : VehicleEnds)
	{
		physics::Vehicle lead{0.0, "em10", "I", 1};
		physics::Vehicle second{0.0, "em10", "II", 0};
		prepareAuxiliaries(lead);
		prepareAuxiliaries(second);
		connectEM10(lead, second, end);
		REQUIRE(lead.MainSwitchRange() == range_t::local);
		REQUIRE(lead.MainSwitch(false, lead.MainSwitchRange()));
		CHECK(second.lineBreaker.IsClosed());
		REQUIRE(engine_start::engine(lead, lead, 2) == &second);
		REQUIRE(engine_start::engine(lead, lead, 3) == nullptr);
		REQUIRE(engine_start::remote_switch::open(second));
		lead.LastSwitchingTime = lead.CtrlDelay + 1.0;
		REQUIRE(lead.MainSwitch(true, lead.MainSwitchRange()));
		CHECK_FALSE(second.lineBreaker.IsClosed());
		second.LastSwitchingTime = second.CtrlDelay + 1.0;
		engine_start::remote_switch button;
		second.pantographAir.SetForTest(3.4, false);
		button.update(&second, true, false, 1.0, true);
		button.update(&second, false, false, 0.01, true);
		CHECK_FALSE(second.lineBreaker.IsClosed());
		second.pantographAir.SetForTest(4.6, false);
		second.PantPressureSwitchCheck();
		button.update(&second, true, false, second.InitialCtrlDelay() + 0.1, true);
		CHECK_FALSE(second.lineBreaker.IsClosed());
		button.update(&second, false, false, 0.01, true);
		CHECK(second.lineBreaker.IsClosed());
		second.EnginePowerSource.CollectorParameters.MinV = 0.0; // PCPA acts even without undervoltage protection
		second.pantographAir.SetForTest(3.4, true);
		second.PantPressureSwitchCheck();
		CHECK_FALSE(second.lineBreaker.IsClosed());
		CHECK(lead.lineBreaker.IsClosed());
	}
}

TEST_CASE("EM10 - remote NP and NC act only after start and trip only the affected locomotive")
{
	physics::Vehicle lead{0.0, "em10", "I", 1};
	physics::Vehicle second{0.0, "em10", "II", 0};
	prepareAuxiliaries(lead);
	prepareAuxiliaries(second);
	connectEM10(lead, second);
	SUBCASE("NP")
	{
		second.SetEquipmentFaults(EquipmentFault::converter);
		REQUIRE(lead.ConverterSwitch(true));
		second.ConverterCheck(2.9);
		CHECK(second.lineBreaker.IsClosed());
		second.ConverterCheck(0.2);
		CHECK(second.converter.IsOverloaded());
		REQUIRE(lead.ConverterSwitch(false));
	}
	SUBCASE("NC")
	{
		second.SetEquipmentFaults(EquipmentFault::compressor);
		reservoir(second, 5.0);
		REQUIRE(lead.CompressorSwitch(true));
		second.CompressorCheck(3.9);
		CHECK(second.lineBreaker.IsClosed());
		second.CompressorCheck(0.2);
		CHECK(second.EM10Auxiliaries().Status().nc);
		REQUIRE(lead.CompressorSwitch(false));
	}
	CHECK(lead.lineBreaker.IsClosed());
	CHECK_FALSE(second.lineBreaker.IsClosed());
	CHECK_FALSE(second.RelayReset(relay_t::primaryconverteroverload, range_t::local));
	second.LastSwitchingTime = second.CtrlDelay + 1.0;
	CHECK_FALSE(second.MainSwitch(true, range_t::local));
	second.SetEquipmentFaults({});
	REQUIRE(second.RelayReset(relay_t::primaryconverteroverload, range_t::local));
	CHECK(second.MainSwitch(true, range_t::local));
}

TEST_CASE("EM10 - a corrupt auxiliary timer cannot restore a live circuit")
{
	physics::Vehicle v{0.0, "em10", "I", 1};
	prepareAuxiliaries(v);
	REQUIRE(v.ConverterSwitch(true));
	v.ConverterCheck(4.0);
	REQUIRE(v.converter.IsRunning());
	simulation::snapshot::record saved;
	v.SnapshotSave(saved);
	saved.set_numbers("em10aux", std::array{5.0, 0.0, 0.0});
	v.SnapshotLoad(saved);
	CHECK_FALSE(v.lineBreaker.IsClosed());
	CHECK_FALSE(v.converter.IsRunning());
	CHECK(v.EM10Auxiliaries().Status().nc);
}

TEST_CASE("EM10 - loading a snapshot preserves the remaining PTC delay and a latched NC")
{
	physics::Vehicle v{0.0, "em10", "I", 1};
	prepareAuxiliaries(v);
	reservoir(v, 5.0);
	REQUIRE(v.CompressorSwitch(true));
	v.CompressorCheck(3.0);
	simulation::snapshot::record starting;
	v.SnapshotSave(starting);
	v.CompressorCheck(2.0);
	REQUIRE_FALSE(v.EM10Auxiliaries().StartingCompressor());
	v.SnapshotLoad(starting);
	v.SetEquipmentFaults(EquipmentFault::compressor);
	v.CompressorCheck(0.9);
	CHECK(v.lineBreaker.IsClosed());
	v.CompressorCheck(0.2);
	REQUIRE(v.EM10Auxiliaries().Status().nc);
	simulation::snapshot::record tripped;
	v.SnapshotSave(tripped);
	v.SnapshotLoad(starting);
	CHECK_FALSE(v.EM10Auxiliaries().Status().nc);
	v.SnapshotLoad(tripped);
	CHECK(v.EM10Auxiliaries().Status().nc);
	CHECK_FALSE(v.lineBreaker.IsClosed());
	CHECK_FALSE(v.air.compressor.IsRunning());
}

TEST_CASE("EM10 - AI starts from cold, powers and brakes a single locomotive or a pair")
{
	for (bool const multiple : {false, true})
	{
		CAPTURE(multiple);
		test::consist train;
		auto fixture{em10Fixture()};
		fixture.set("Cntrl", "LineContactorsInterlock", "MotorBlowers").set("Cntrl", "MotorBlowersStart", "Manual");
		auto &lead{train.add(fixture, 1).physics()};
		auto const jumper{Coupling::coupler | Coupling::brakeHose | Coupling::mainHose | Coupling::control};
		auto *second{multiple ? &train.add(fixture, 0, jumper).physics() : nullptr};
		auto const driver{test::driving(train)};
		test::track const dry{.friction = 0.25, .voltage = test::catenary_3kv, .name = "EM10 AI"};
		bool ready{};
		for (int s = 0; s < 300 && !ready; ++s)
		{
			lead.BatterySwitch(true);
			if (lead.lowVoltage.Is24vAvailable())
			{
				lead.CabActivisation();
			}
			em10_driver::PrepareAir(lead);
			lead.OperatePantographsValve(operation_t::enable);
			lead.OperatePantographValve(VehicleEnd::rear, operation_t::enable);
			if (lead.EnginePowerSourceVoltage() > lead.TractionSupplyMinVoltage())
			{
				ready = em10_driver::Prepare(lead, 1);
			}
			if (!ready)
			{
				CHECK(lead.DirActive == 0);
				CHECK(lead.MainCtrlPos() == 0);
			}
			test::drive(driver, dry, 1.0);
		}
		REQUIRE(ready);
		REQUIRE(lead.EM10Partner() == second);
		REQUIRE(lead.EM10Switchgear().Status().selector == 1);
		REQUIRE(lead.pantographAir.IsConnectedToMainReservoir());
		REQUIRE(em10_driver::GroupsReady(lead));
		if (second)
		{
			CHECK(second->lineBreaker.IsClosed());
			CHECK(second->converter.IsRunning());
			CHECK(second->pantographAir.IsConnectedToMainReservoir());
			CHECK(second->EM10Switchgear().Status().selector == 1);
		}
		test::release_brakes(lead);
		test::drive(driver, dry, 30.0);
		for (int i = 0; i < 7; ++i)
		{
			REQUIRE(em10_driver::IncreasePower(lead));
		}
		test::drive(driver, dry, 7.0);
		CHECK(lead.ShowCurrent(1) == doctest::Approx(155.0));
		REQUIRE(lead.Vel > 5.0);
		auto const speed{lead.Vel};
		int const count{multiple ? 2 : 1};
		CHECK_FALSE(em10_driver::IncreaseBrake(lead, count + 1));
		REQUIRE(em10_driver::IncreaseBrake(lead, count));
		CHECK(lead.MainCtrlPos() == 0);
		CHECK(lead.DynamicBrakeRatio() == doctest::Approx(2.0 / 6));
		CHECK_FALSE(em10_driver::IncreasePower(lead));
		test::drive(driver, dry, 1.0);
		CHECK(lead.EM10Brake().force > 0.0);
		CHECK(lead.Vel < speed);
		if (second)
		{
			CHECK(second->EM10Brake().force > 0.0);
		}
		for (int position = 3; position <= 6; ++position)
		{
			REQUIRE(em10_driver::IncreaseBrake(lead, count));
			CHECK(lead.DynamicBrakeRatio() == doctest::Approx(position / 6.0));
		}
		CHECK_FALSE(em10_driver::IncreaseBrake(lead, count));
		for (int position = 6; position >= 2; --position)
		{
			REQUIRE(em10_driver::DecreaseBrake(lead));
		}
		CHECK(lead.DynamicBrakeRatio() == 0.0);
		CHECK_FALSE(em10_driver::DecreaseBrake(lead));
		test::drive(driver, dry, 5.0);
		REQUIRE(em10_driver::IncreasePower(lead));
		test::drive(driver, dry, 1.0);
		CHECK(lead.ShowCurrent(1) > 0.0);
		if (second)
		{
			CHECK(second->DynamicBrakeRatio() == 0.0);
		}
	}
}

TEST_CASE("EM10 - AI waits for both selectors and retries a missed step")
{
	for (int const desk : {1, -1})
	{
		for (auto const end : VehicleEnds)
		{
			physics::Vehicle lead{0.0, "em10", "I", desk};
			physics::Vehicle second{0.0, "em10", "II", 0};
			powerUp(lead);
			powerUp(second);
			connectEM10(lead, second, end);
			lead.ConverterSwitch(true);
			lead.ConverterCheck(4.0);
			second.ConverterCheck(4.0);
			step(lead, 1.0);
			step(second, 1.0);
			second.SetSpeedForTest(3.0);
			CHECK_FALSE(em10_driver::Prepare(lead, -desk));
			CHECK_FALSE(em10_driver::IncreasePower(lead));
			second.SetSpeedForTest(0.0);
			REQUIRE(em10_driver::Prepare(lead, -desk));
			CHECK(lead.DirAbsolute == -desk);
			CHECK(second.EM10Switchgear().Status().selector == -1);
			REQUIRE(em10_driver::Prepare(lead, desk));
			CHECK(lead.DirAbsolute == desk);
			CHECK(second.EM10Switchgear().Status().selector == 1);
		}
	}
}

TEST_CASE("EM10 - AI cannot start through a local NC trip and recovers after repair")
{
	physics::Vehicle lead{0.0, "em10", "I", 1};
	physics::Vehicle second{0.0, "em10", "II", 0};
	prepareAuxiliaries(lead);
	prepareAuxiliaries(second);
	connectEM10(lead, second);
	second.SetEquipmentFaults(EquipmentFault::compressor);
	reservoir(second, 5.0);
	REQUIRE(lead.CompressorSwitch(true));
	second.CompressorCheck(4.0);
	REQUIRE(second.EM10Auxiliaries().Status().nc);
	CHECK_FALSE(em10_driver::Prepare(lead, 1));
	CHECK(lead.lineBreaker.IsClosed());
	CHECK_FALSE(second.lineBreaker.IsClosed());
	CHECK(lead.DirActive == 0);
	CHECK_FALSE(em10_driver::IncreasePower(lead));
	second.SetEquipmentFaults({});
	second.LastSwitchingTime = second.CtrlDelay + 1.0;
	CHECK_FALSE(em10_driver::Prepare(lead, 1));
	CHECK(second.lineBreaker.IsClosed());
	CHECK_FALSE(second.EM10Auxiliaries().Status().nc);
	for (auto *loco : {&lead, &second})
	{
		loco->mainPipe.SetPressure(7.0);
		loco->ConverterCheck(4.0);
		step(*loco, 1.0);
	}
	CHECK(em10_driver::Prepare(lead, 1));
	CHECK(em10_driver::GroupsReady(lead));
}
