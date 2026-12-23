#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "physics/brakes.h"
#include "simulation/simulationsnapshot.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <format>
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

namespace
{
test::definition automaticLocomotive()
{
	return test::definition::source("docs/epa42_v1/epa42-psr.fiz");
}

// Use the save format to start the same locomotive with a different charge in each
// physical section. The ordinary air preparation then settles the open-circuit readings.
void initialCharge(test::vehicle &engine, std::array<double, 4> const &soc)
{
	namespace snap = simulation::snapshot;
	snap::document file;
	auto &record{file.add("vehicle", "test")};
	engine->SnapshotSave(record);
	auto sections{snap::text_numbers(record.text("packsections"))};
	REQUIRE(sections.size() == 7 * soc.size());
	for (std::size_t i = 0; i < soc.size(); ++i)
		sections[7 * i] = engine->TractionPack()->config.capacityAh * soc[i];
	record.set("packsections", snap::numbers_text(sections));
	engine->SnapshotLoad(record);
	for (std::size_t i = 0; i < soc.size(); ++i)
		REQUIRE(engine->TractionPack()->Section(i).chargeAh == doctest::Approx(760 * soc[i]));
}
} // namespace

TEST_CASE("EPA42: PSR senses the magnitude of S2 current with a strict 150 A threshold")
{
	test::vehicle engine{automaticLocomotive(), 0.0, "test", 1};
	prepare(engine);
	auto &cab{engine.physics()};
	REQUIRE(cab.AutoRelayFlag());
	CHECK(cab.IminLo == 150);
	CHECK(cab.IminHi == 150);
	CHECK(cab.Imin() == 150);
	CHECK(cab.ImaxLo() == 540);
	CHECK(cab.ImaxHi() == 540);
	CHECK(cab.BackwardsBranchesAllowed == 2);
	REQUIRE(cab.RlistSize == 14);
	for (int pos = 1; pos <= 14; ++pos)
	{
		auto const &row{cab.RList[pos]};
		CHECK(row.Relay == pos);
		CHECK(row.AutoSwitch == (pos < 14));
		CHECK(row.ScndAct == std::max(0, pos - 11));
	}
	firstNotch(engine);
	REQUIRE(cab.IncMainCtrl(1));
	cab.Im = 149.99;
	CHECK_FALSE(cab.AutoRelayCheck());
	cab.lineContactors.AdvanceSwitchTimer(0.11);
	for (auto const amps : {-151., -150., 150., 151.})
	{
		cab.Im = amps;
		CHECK_FALSE(cab.AutoRelayCheck());
		CHECK(cab.MainCtrlActualPos == 1);
	}
	cab.Im = -149.99;
	REQUIRE(cab.AutoRelayCheck());
	CHECK(cab.MainCtrlActualPos == 2);
	cab.lineContactors.AdvanceSwitchTimer(1);
	CHECK_FALSE(cab.AutoRelayCheck()); // at the requested notch
	REQUIRE(cab.IncMainCtrl(1));
	cab.lineContactors.ForceOpen(true);
	cab.lineContactors.AdvanceSwitchTimer(1);
	cab.AutoRelayCheck();
	CHECK_FALSE(cab.lineContactors.IsClosed());
	CHECK(cab.MainCtrlActualPos < 3);
}

TEST_CASE("EPA42: ideal diode paths with a half-charged SBA4")
{
	test::vehicle engine{automaticLocomotive()};
	initialCharge(engine, {1, 1, 1, 0.5});
	auto const &pack{*engine->TractionPack()};
	// Equal resistances of 20 milliohm per section. At 4P, DA4 blocks SBA4
	// below 675 A total. At 2S2P, DA2 blocks the lower pair below 112.5 A.
	// In 4S, all the diodes between sections block and the same current flows in each.
	struct Point
	{
		int series;
		double current;
		double voltage;
		std::array<double, 4> amps;
	};
	for (auto const &point : {Point{1, 300, 178, {100, 100, 100, 0}}, Point{1, 900, 174.375, {281.25, 281.25, 281.25, 56.25}},
	                          Point{2, 100, 356, {100, 100, 0, 0}}, Point{2, 300, 351.75, {206.25, 206.25, 93.75, 93.75}},
	                          Point{4, 300, 691.5, {300, 300, 300, 300}}})
	{
		CAPTURE(point.series);
		CAPTURE(point.current);
		physics::StoragePort::Result trial;
		REQUIRE(pack.Evaluate({{physics::StoragePort::Mode::traction, point.series}, point.current, 0.01}, trial));
		REQUIRE(trial.trip == physics::StoragePort::Trip::none);
		CHECK(trial.point.voltage == doctest::Approx(point.voltage));
		for (std::size_t i = 0; i < point.amps.size(); ++i)
			CHECK(trial.point.sections[i].current == doctest::Approx(point.amps[i]));
	}
}

TEST_CASE("EPA42: PSR steps to the requested notch through all four battery and motor circuits")
{
	struct Run
	{
		char const *filename;
		bool reverse;
		std::array<double, 4> soc;
	};
	for (auto const &run : {Run{"psr-full.csv", false, {1, 1, 1, 1}}, Run{"psr-partial.csv", false, {0.6, 0.6, 0.6, 0.6}},
	                        Run{"psr-weak.csv", false, {0.6, 0.6, 0.6, 0.3}}, Run{"psr-reverse.csv", true, {1, 1, 1, 1}}})
	{
		CAPTURE(run.filename);
		test::vehicle engine{automaticLocomotive(), 0.0, "test", 1};
		initialCharge(engine, run.soc);
		prepare(engine, run.reverse);
		auto &cab{engine.physics()};
		auto const &pack{*cab.TractionPack()};
		std::ofstream trace;
		openTrace(trace, run.filename);
		// Wind the handle to 14 before the first movement of the camshaft.
		for (int n = 0; n < 14; ++n)
			REQUIRE(cab.IncMainCtrl(1));
		REQUIRE(cab.MainCtrlActualPos == 0);
		int reached{0}, changedAt{0};
		double previousMotor{}, previousPack{};
		for (int i = 0; i < 18000; ++i)
		{
			if (cab.SecuritySystem.is_blinking())
				cab.SecuritySystemReset();
			engine.begin_step();
			engine.forces(0.01);
			if (trace.is_open())
				traceStep(trace, cab, 0.01 * i, "psr");
			REQUIRE(cab.lineBreaker.IsClosed());
			REQUIRE(cab.MainCtrlPos() == 14);
			auto const motor{std::abs(cab.Im)};
			if (cab.MainCtrlActualPos != reached)
			{
				CAPTURE(i);
				CAPTURE(reached);
				CAPTURE(previousMotor);
				CAPTURE(motor);
				REQUIRE(cab.MainCtrlActualPos == reached + 1);
				REQUIRE(cab.lineContactors.IsClosed());
				CHECK(i - changedAt >= (reached == 0 ? 50 : 10));
				CHECK(previousMotor < 150);
				CHECK(motor > 0);
				CHECK((cab.Im < 0) == run.reverse);
				changedAt = i;
				reached = cab.MainCtrlActualPos;
				auto const &row{cab.RList[reached]};
				CHECK(row.Bn == (reached < 8 ? 1 : 2));
				CHECK(row.Mn * row.Bn == 2);
				CHECK(pack.Current() == doctest::Approx(motor * row.Bn));
				auto const &sections{pack.LastPoint().sections};
				if (run.soc[3] < run.soc[0] && reached < 4)
				{
					CHECK(sections[3].current < sections[0].current);
					if (reached > 1)
					{
						CHECK(sections[0].current == doctest::Approx(sections[1].current));
						CHECK(sections[2].current == doctest::Approx(sections[3].current));
					}
				}
				if (reached == 5)
				{
					CHECK(cab.RList[4].R == doctest::Approx(0.72));
					CHECK(row.R == doctest::Approx(0.84));
					CHECK(motor < previousMotor);
				}
				if (reached == 8)
				{
					CHECK(row.sectionsInSeries == 4);
					CHECK(previousPack == doctest::Approx(previousMotor));
					CHECK_FALSE(cab.SlippingWheels());
					for (auto const &section : pack.LastPoint().sections)
						CHECK(section.current == doctest::Approx(2 * motor));
				}
				if (reached >= 9)
					CHECK(previousPack > 150); // the pack current would still hold the relay
			}
			previousMotor = motor;
			previousPack = pack.Current();
			engine.move({}, 0.01, {}, cab.brakePipe.Pressure());
			if (reached == 14 && i - changedAt == 50)
				break;
		}
		REQUIRE(reached == 14);
		CHECK(pack.TripReason() == physics::StoragePort::Trip::none);
		CHECK_FALSE(cab.FuseFlag);
		CHECK(cab.Vel < 90);
		for (int n = 0; n < 14; ++n)
			REQUIRE(cab.DecMainCtrl(1));
		for (int step = 1; step <= 200; ++step)
		{
			engine.begin_step();
			engine.forces(0.01);
			if (trace.is_open())
				traceStep(trace, cab, 0.01 * (changedAt + 50 + step), "return");
			if (cab.MainCtrlActualPos != reached)
			{
				REQUIRE(cab.MainCtrlActualPos == reached - 1);
				--reached;
			}
			engine.move({}, 0.01, {}, cab.brakePipe.Pressure());
		}
		CHECK(reached == 0);
		CHECK(cab.lineBreaker.IsClosed());
		CHECK_FALSE(cab.lineContactors.IsClosed());
		CHECK(pack.Current() == 0);
	}
}

TEST_CASE("EPA42: a one-branch reverse restriction holds at 7 but still permits return to zero")
{
	test::vehicle engine{automaticLocomotive(), 0.0, "test", 1};
	prepare(engine, true);
	engine->BackwardsBranchesAllowed = 1;
	for (int n = 0; n < 14; ++n)
		REQUIRE(engine->IncMainCtrl(1));
	engine.run(12);
	CHECK(engine->MainCtrlPos() == 14);
	CHECK(engine->MainCtrlActualPos == 7);
	CHECK(engine->Im < 0);
	CHECK(std::abs(engine->Im) < 150);
	for (int n = 0; n < 14; ++n)
		REQUIRE(engine->DecMainCtrl(1));
	engine.run(1);
	CHECK(engine->MainCtrlActualPos == 0);
	CHECK_FALSE(engine->lineContactors.IsClosed());
}

TEST_CASE("EPA42: observe the eight SO changes on 4 to 5 and use the field step from RList")
{
	test::vehicle engine{automaticLocomotive()};
	auto &cab{engine.physics()};
	auto &net{cab.lowVoltage.Circuit()};
	using Bus = physics::LowVoltageBus;
	REQUIRE(net.AddSource(Bus::control, 110, 0.1));
	// Figure 2 gives the steady states only. Independent actuators and their parameters are test assumptions.
	physics::Contactor::Config config{110, 110, 2.2, 0.7, 0.2, 0.05, 0.03, 110};
	config.startingContactor = true;
	physics::LowVoltageCircuit::Coils onFour;
	physics::LowVoltageCircuit::Coils onFive;
	for (int i = 1; i <= 8; ++i)
	{
		config.name = std::format("SO{}", i);
		auto const id{net.AddContactor(Bus::control, config).value()};
		(i <= 6 ? onFour : onFive).push_back(id);
	}
	physics::LowVoltageCircuit::Coils all{onFour};
	all.insert(all.end(), onFive.begin(), onFive.end());
	REQUIRE(net.SetProgram({{{{}, {}}, {{4, 0}, onFour}, {{5, 0}, onFive}, {{12, 1}, all}}, {}}));
	cab.MainCtrlActualPos = 4;
	cab.UpdateBatteryVoltage(0.2);
	cab.MainCtrlActualPos = 5;
	REQUIRE(cab.CtrlDelay == doctest::Approx(0.1));
	REQUIRE(cab.CtrlDownDelay == doctest::Approx(cab.CtrlDelay));
	cab.UpdateBatteryVoltage(0.099);
	REQUIRE(cab.lowVoltage.CircuitSettled());
	REQUIRE(net.CoilCount() == 8);
	for (std::size_t i = 0; i < net.CoilCount(); ++i)
	{
		auto const id{net.CoilBranch(i)};
		CHECK(net.Commanded(id) == (i >= 6));
		CHECK(net.ContactorAt(id).Closed() == (i < 6));
	}
	cab.UpdateBatteryVoltage(0.001);
	REQUIRE(net.Synchronized());
	for (auto const id : all)
		CHECK(net.ContactorAt(id).Closed() == net.Commanded(id));
	cab.MainCtrlActualPos = 12;
	cab.ScndCtrlActualPos = 0;
	cab.UpdateBatteryVoltage(0.2);
	CHECK(net.PositionKnown());
	CHECK(net.AppliedPosition().shunt == 1);
	CHECK(cab.ScndCtrlActualPos == 0);
}

TEST_CASE("EPA42: a failed LV pickup cannot stop the actual automatic starting sequence")
{
	test::vehicle engine{automaticLocomotive(), 0.0, "test", 1};
	prepare(engine);
	auto &cab{engine.physics()};
	auto &net{cab.lowVoltage.Circuit()};
	using Bus = physics::LowVoltageBus;
	REQUIRE(net.AddSource(Bus::battery, 110, 0.1));
	REQUIRE(net.Connect(Bus::battery, Bus::control, 0.01));
	physics::Contactor::Config const config{110, 110, 2.2, 0.7, 0.2, 0.05, 0.03};
	auto const coil{net.AddContactor(Bus::control, config, 0.1).value()};
	physics::LowVoltageCircuit::Program table;
	table.rows = {{{}, {}}, {{1, 0}, {coil}}, {{2, 0}, {coil}}, {{3, 0}, {}}};
	table.transitions = {{{}, {1, 0}, {{{coil}, {coil}, {}, 0.5}}}};
	REQUIRE(net.SetProgram(table));
	for (int n = 0; n < 3; ++n)
		REQUIRE(cab.IncMainCtrl(1));
	for (int i = 0; i < 3000 && cab.MainCtrlActualPos < 3; ++i)
		engine.run(0.01);
	REQUIRE(cab.lowVoltage.CircuitSettled());
	CHECK(net.FuseBlown(coil));
	CHECK_FALSE(net.ContactorAt(coil).Closed());
	CHECK(net.InTransition());
	CHECK_FALSE(net.Synchronized());
	CHECK(cab.lineContactors.IsClosed());
	CHECK(cab.MainCtrlActualPos == 3);
	CHECK(net.ObservedPosition().main == 3);
}
