#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "physics/brakes.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <numbers>
#include <numeric>
#include <ostream>
#include <string_view>

namespace
{
test::definition locomotive()
{
	return test::definition::source("docs/epa42_v1/epa42-test.fiz");
}

// Charge the air system before the run. Neither the brake pipe nor the reservoir is
// held at a fixed pressure during the drive. The track is level and has no wire.
void prepare(test::vehicle &engine, bool const reverse = false)
{
	auto &cab{engine.physics()};
	engine.hold_main_reservoir(8);
	engine.hold_brake_pipe(5);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_RP));
	cab.DecLocalBrakeLevel(LocalBrakePosNo);
	cab.DecManualBrakeLevel(ManualBrakePosNo);
	cab.SpringBrakeActivate(false);
	engine.run(180);
	cab.BatterySwitch(true, range_t::local);
	cab.CabActivisation();
	engine.run(0.6);
	engine.hold_brake_pipe(-1);
	engine.hold_main_reservoir(-1);
	REQUIRE(cab.brakes.cylinderPressure < 0.01);
	REQUIRE(cab.MainSwitch(true, range_t::local));
	REQUIRE((reverse ? cab.DirectionBackward() : cab.DirectionForward()));
}

// Sample immediately after the force step. The movement can already move the camshaft
// to the next notch. Speed and distance belong to the start, charge and energy to the end.
void traceStep(std::ostream &out, physics::Vehicle const &cab, double const time, std::string_view const phase)
{
	auto const &row{cab.RList[cab.MainCtrlActualPos]};
	auto const &pack{*cab.TractionPack()};
	auto const state{pack.TakeSnapshot()};
	constexpr std::array field{100.0, 71.5, 45.0, 28.5};
	out << time << ';' << phase << ';' << 1000 * cab.DistCounter() << ';' << cab.Vel
	    << ';' << cab.MainCtrlPos() << ';' << cab.MainCtrlActualPos << ';' << row.sectionsInSeries
	    << ';' << row.Bn << ';' << row.Mn << ';' << row.R << ';' << row.ScndAct << ';' << field[row.ScndAct]
	    << ';' << cab.lineBreaker.IsClosed() << ';' << cab.lineContactors.IsClosed()
	    << ';' << pack.TerminalVoltage() << ';' << cab.Im << ';' << pack.Current();
	for (std::size_t i = 0; i < state.sections.size(); ++i)
		out << ';' << state.lastPoint.sections[i].terminalVoltage << ';' << state.lastPoint.sections[i].current
		    << ';' << state.sections[i].chargeAh << ';' << state.sections[i].polarizationVoltage;
	out << ';' << state.deliveredKwh << ';' << cab.Ft() / 1000 << ';' << cab.RailTractionForce() / 1000
	    << ';' << cab.Fb() / 1000 << ';' << cab.SlippingWheels() << ';' << cab.brakePipe.Pressure()
	    << ';' << cab.brakes.cylinderPressure << ';' << cab.air.MainReservoirPressure()
	    << ';' << static_cast<int>(pack.TripReason()) << ';' << (state.limitingSection ? *state.limitingSection + 1 : 0)
	    << ';' << cab.FuseFlag;
	for (auto const load : cab.Wheelsets().NormalLoads())
		out << ';' << load / 1000;
	for (auto const slip : cab.Wheelsets().SlipVelocities())
		out << ';' << slip;
	out << '\n';
}

void traceHeader(std::ostream &out)
{
	out << std::setprecision(12)
	    << "t_s;phase;s_m;v_kmh;command;actual;Ns;Bn;Mn;R_ohm;ScndAct;field_pct;WS;LS;Ubat_V;Im_A;Ibat_A";
	for (int i = 1; i <= 4; ++i)
		out << ";U" << i << "_V;I" << i << "_A;Q" << i << "_Ah;Upol" << i << "_V";
	out << ";energy_kWh;Fmotor_kN;Frail_kN;Fbrake_kN;slip;pipe_bar;cylinder_bar;reservoir_bar;trip;section;motor_fuse"
	    << ";N1_kN;N2_kN;N3_kN;N4_kN;slip1_ms;slip2_ms;slip3_ms;slip4_ms\n";
}

void openTrace(std::ofstream &trace, char const *filename)
{
	if (auto const flag{std::getenv("EU07_EPA42_TRACE")}; flag && std::string_view{flag} == "1")
	{
		trace.open(filename);
		REQUIRE(trace.is_open());
		traceHeader(trace);
	}
}

void firstNotch(test::vehicle &engine)
{
	REQUIRE(engine->IncMainCtrl(1));
	for (int i = 0; i < 80 && !engine->lineContactors.IsClosed(); ++i)
		engine.run(0.01);
	REQUIRE(engine->MainCtrlActualPos == 1);
	REQUIRE(engine->lineContactors.IsClosed());
}
} // namespace

TEST_CASE("EPA42: the 6D running gear and brakes carry a 64 tonne battery locomotive")
{
	test::vehicle engine{locomotive()};
	engine.begin_step();
	CHECK(engine->Mass() == 64000);
	CHECK(engine->Mred() == 10000);
	CHECK(engine->TotalMass() == 74000);
	CHECK(engine->Power == 340);
	CHECK(engine->AxleArangement == "2'Bo'");
	CHECK(engine->AxleInertialMoment == 4000);
	CHECK(engine->Transmision.Efficiency == 1);
	CHECK(engine->lowVoltage.config.nominalBatteryVoltage == 110);
	auto const &brake{engine->brakes.config};
	CHECK(brake.distributorType == TBrakeValve::LSt);
	CHECK(brake.driverValveType == TBrakeHandle::FV4a);
	CHECK(brake.independentValveType == TBrakeHandle::FD1);
	CHECK(brake.maxCylinderPressure[3] == doctest::Approx(4));
	CHECK(brake.cylinders.count == 4);
	CHECK(engine->TotalMassxg == doctest::Approx(64000 * 9.81));
	CHECK(engine->TractionAdhesionLimit(0.25) == doctest::Approx(78480));
}

TEST_CASE("EPA42: Test_R0 independent operating points before adhesion")
{
	struct Point
	{
		int position;
		double speed;
		double volts;
		double motor;
		double section;
		double force;
	};
	for (auto const point : {Point{1, 0, 177.72, 455.01, 113.75, 108.68}, Point{4, 5, 692.70, 341.29, 341.29, 75.10},
	                         Point{5, 5, 694.72, 315.97, 315.97, 67.82}, Point{7, 10, 697.49, 281.34, 281.34, 58.01},
	                         Point{8, 10, 660.73, 370.42, 740.84, 83.58}, Point{11, 30, 696.19, 148.79, 297.58, 23.26},
	                         Point{12, 30, 684.78, 220.15, 440.30, 33.34}, Point{13, 30, 667.58, 327.65, 655.30, 47.05},
	                         Point{14, 30, 649.37, 441.42, 882.84, 59.66}})
	{
		CAPTURE(point.position);
		test::vehicle engine{locomotive(), 0.0, "test", 1};
		engine->BatterySwitch(true, range_t::local);
		engine->CabActivisation();
		engine.run(0.6);
		REQUIRE(engine->MainSwitch(true, range_t::local));
		REQUIRE(engine->DirectionForward());
		engine->SetMainCtrlPos(point.position);
		engine->MainCtrlActualPos = point.position;
		engine->lineContactors.Close();
		engine->SetSpeedForTest(point.speed);
		engine->TractionForce(0.01);
		auto const &pack{*engine->TractionPack()};
		CHECK(std::abs(pack.TerminalVoltage() - point.volts) < 0.006);
		CHECK(std::abs(engine->Im - point.motor) < 0.006);
		CHECK(std::abs(engine->Ft() / 1000 - point.force) < 0.006);
		for (auto const &section : pack.LastPoint().sections)
			CHECK(std::abs(section.current - point.section) < 0.006);
	}
}

TEST_CASE("EPA42: traction and load transfer stay on the short hood bogie in either direction")
{
	for (bool const reverse : {false, true})
	{
		CAPTURE(reverse);
		test::vehicle engine{locomotive(), 0.0, "test", 1};
		prepare(engine, reverse);
		firstNotch(engine);
		engine->RunningTrack.friction = 0.03;
		for (int i = 0; i < 10 && !engine->SlippingWheels(); ++i)
			engine.forces(0.01);
		auto const loads{engine->Wheelsets().NormalLoads()};
		auto const forces{engine->Wheelsets().CreepForces()};
		REQUIRE(loads.size() == 4);
		REQUIRE(forces.size() == 4);
		CHECK(loads[0] == loads[1]);
		CHECK((loads[2] > loads[3]) == reverse);
		CHECK(std::accumulate(loads.begin(), loads.end(), 0.0) == doctest::Approx(64000 * 9.81));
		CHECK(forces[0] == doctest::Approx(0));
		CHECK(forces[1] == doctest::Approx(0));
		CHECK(forces[2] * engine->Ft() > 0);
		CHECK(forces[3] * engine->Ft() > 0);
		REQUIRE(engine->SlippingWheels());
		CHECK(std::abs(engine->RailTractionForce()) < std::abs(engine->Ft()));
		auto const slips{engine->Wheelsets().SlipVelocities()};
		CHECK(engine->nrot() * std::numbers::pi * engine->WheelDiameter() == doctest::Approx((slips[2] + slips[3]) / 2));
	}
}

TEST_CASE("EPA42: simplified adhesion limits traction to one bogie and braking to both")
{
	test::vehicle engine{locomotive(), 0.0, "test", 1};
	auto &cab{engine.physics()};
	cab.WheelsetsForTest().config.enabled = false;
	SUBCASE("wheelspin on starting")
	{
		bool reverse{false};
		SUBCASE("forwards") {}
		SUBCASE("backwards") { reverse = true; }
		prepare(engine, reverse);
		firstNotch(engine);
		cab.RunningTrack.friction = 0.125;
		engine.forces(0.01);
		CHECK(cab.SlippingWheels());
		CHECK(std::abs(cab.Ft()) > 100000);
		CHECK(cab.RailTractionForce() == doctest::Approx(reverse ? -78480 : 78480));
	}
	SUBCASE("sliding with a pneumatic brake application")
	{
		prepare(engine);
		cab.SetSpeedForTest(10);
		cab.brakes.cylinderPressure = 4;
		cab.RunningTrack.friction = 0.015;
		auto const limit{64000 * 9.81 * cab.Adhesive(cab.RunningTrack.friction)};
		engine.forces(0.01);
		CHECK(cab.SlippingWheels());
		CHECK(cab.Ft() == 0);
		CHECK(cab.Fb() == doctest::Approx(limit));
	}
}

TEST_CASE("EPA42: changing topology without a time step preserves the four physical sections")
{
	test::vehicle engine{locomotive(), 0.0, "test", 1};
	prepare(engine);
	firstNotch(engine);
	engine.run(0.1);
	auto const &pack{*engine->TractionPack()};
	auto const before{pack.TakeSnapshot()};
	REQUIRE(before.deliveredKwh > 0);
	REQUIRE(before.sections.front().polarizationVoltage > 0);
	for (int const position : {2, 4, 7, 8, 14, 1})
	{
		engine->SetMainCtrlPos(position);
		engine->MainCtrlActualPos = position;
		CHECK(engine->TractionBatteryConnection().sectionsInSeries == engine->RList[position].sectionsInSeries);
		CHECK(engine->MainCircuitVoltage() > 0);
		engine->SeriesMotorTractionForce(0);
		auto const after{pack.TakeSnapshot()};
		CHECK(after.deliveredKwh == before.deliveredKwh);
		CHECK(after.receivedKwh == before.receivedKwh);
		for (std::size_t i = 0; i < before.sections.size(); ++i)
		{
			CHECK(after.sections[i].chargeAh == before.sections[i].chargeAh);
			CHECK(after.sections[i].polarizationVoltage == before.sections[i].polarizationVoltage);
		}
	}
}

TEST_CASE("EPA42: manual drive through all positions, coast and pneumatic stop without overhead power")
{
	test::vehicle engine{locomotive(), 0.0, "test", 1};
	prepare(engine);
	auto &cab{engine.physics()};
	auto const &pack{*cab.TractionPack()};
	std::ofstream trace;
	openTrace(trace, "epa42-drive.csv");
	std::string_view phase{"ready"};

	// Driver commands for this exercise, in km/h. The camshaft runs at its own rate.
	constexpr std::array speeds{0., 0., 2.5, 3.8, 5., 5., 8., 9., 10., 14., 16., 20., 24., 27., 30.};
	int lastCommand{50}, reached{0}, coast{-1}, brake{-1};
	bool returning{false};
	double coastEnergy{0}, coastSpeed{0}, brakeDistance{0};
	for (int i = 0; i < 20000; ++i)
	{
		if (cab.SecuritySystem.is_blinking())
			cab.SecuritySystemReset();
		if (!returning && i >= lastCommand + 50 && cab.MainCtrlPos() == reached && reached < 14
		    && cab.Vel >= speeds[reached + 1])
		{
			REQUIRE(cab.IncMainCtrl(1));
			lastCommand = i;
			phase = "drive";
		}
		if (!returning && reached == 14 && cab.Vel >= 36)
		{
			for (int n = 14; n > 0; --n)
				REQUIRE(cab.DecMainCtrl(1));
			returning = true;
			phase = "return";
		}
		if (returning && cab.MainCtrlActualPos == 0 && coast < 0)
		{
			coast = i;
			phase = "coast";
			coastSpeed = cab.Vel;
			coastEnergy = pack.TakeSnapshot().deliveredKwh;
		}
		if (coast >= 0 && i == coast + 500)
		{
			CHECK(cab.Vel < coastSpeed);
			CHECK(cab.Vel > 30);
			brakeDistance = cab.DistCounter();
			cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
			brake = i;
			phase = "brake";
		}

		engine.begin_step();
		engine.forces(0.01);
		if (trace.is_open())
			traceStep(trace, cab, i * 0.01, phase);
		REQUIRE(cab.lineBreaker.IsClosed());
		if (!returning && cab.MainCtrlActualPos != reached)
		{
			REQUIRE(cab.MainCtrlActualPos == reached + 1);
			reached = cab.MainCtrlActualPos;
			REQUIRE(cab.Im > 0);
			CHECK(cab.pantographCircuit.SupplyVoltage() == 0);
			CHECK(cab.CatenaryCurrent() == 0);
			if (reached == 7 || reached == 8)
			{
				auto const branches{reached == 7 ? 1 : 2};
				CHECK(pack.Current() == doctest::Approx(branches * cab.Im));
				for (auto const &section : pack.LastPoint().sections)
					CHECK(section.current == doctest::Approx(pack.Current()));
			}
		}
		if (coast >= 0)
		{
			REQUIRE(pack.Current() == 0);
			REQUIRE(cab.Ft() == 0);
		}
		if (brake >= 0 && cab.Vel < 0.001)
			break;
		engine.move({}, 0.01, {}, cab.brakePipe.Pressure());
	}
	REQUIRE(reached == 14);
	REQUIRE(brake > 0);
	CHECK(cab.MainCtrlActualPos == 0);
	CHECK(cab.Vel < 0.001);
	CHECK(cab.brakes.cylinderPressure > 1);
	CHECK(cab.DistCounter() > brakeDistance);
	CHECK(coastEnergy > 0);
	CHECK(pack.TakeSnapshot().deliveredKwh == coastEnergy);
}

TEST_CASE("EPA42: manual start on a slippery rail limits the force transmitted at the wheels")
{
	test::vehicle engine{locomotive(), 0.0, "test", 1};
	prepare(engine);
	auto &cab{engine.physics()};
	test::track rail;
	rail.friction = 0.06;
	std::ofstream trace;
	openTrace(trace, "epa42-slip.csv");
	bool spun{false};
	for (int i = 0; i < 400; ++i)
	{
		if (i == 100)
			REQUIRE(cab.IncMainCtrl(1));
		engine.begin_step();
		engine.forces(0.01);
		if (trace.is_open())
			traceStep(trace, cab, i * 0.01, i < 100 ? "ready" : "drive");
		if (!spun && cab.SlippingWheels())
		{
			spun = true;
			CHECK(cab.RailTractionForce() > 0);
			CHECK(cab.RailTractionForce() < cab.Ft());
		}
		engine.move(rail, 0.01, {}, cab.brakePipe.Pressure());
	}
	CHECK(spun);
	CHECK(cab.Vel > 0);
	CHECK(cab.lineBreaker.IsClosed());
}
