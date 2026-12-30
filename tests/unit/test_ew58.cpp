#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

#include <algorithm>
#include <format>
#include <string_view>
#include <tuple>

namespace {

test::definition motor(std::string_view const car = "ew58-sa") {
	return test::definition::fiz(std::format("ew58_v1/{}", car))
	    .set("Cntrl", "CamshaftType", "NGS-3WE")
	    .set("Circuit", "IminLo", 225)
	    .set("Circuit", "IminMed", 360)
	    .set("Circuit", "IminMedPos", 3)
	    .set("Circuit", "IminHiPos", 4);
}

void tick(physics::Vehicle &car, double const dt = 0.31) {
	car.lineContactors.AdvanceSwitchTimer(dt);
	car.AutoRelayCheck(dt);
}

void start(physics::Vehicle &car, int const handle = 4) {
	car.CabActive = 1;
	car.DirActive = 1;
	car.lineBreaker.Close();
	car.brakePipe.SetPressure(5.0);
	car.brakes.cylinderPressure = 0.0;
	car.SetMainCtrlPos(handle);
	tick(car);
	REQUIRE(car.lineContactors.IsClosed());
	REQUIRE(car.MainCtrlActualPos == 1);
}

void advance(physics::Vehicle &car, int const position) {
	for (int i = 1; i < position; ++i) {
		tick(car);
		REQUIRE(car.MainCtrlActualPos == i + 1);
	}
}

test::track const wired{.voltage = test::catenary_3kv};

void prepare(test::consist &train, double const speed) {
	train.add(motor(), 1, test::consist::full_coupling, speed);
	train.add(test::definition::fiz("ew58_v1/ew58-d"), 0, test::consist::full_coupling, speed);
	train.add(motor("ew58-sb"), 0, test::consist::full_coupling, speed);
	REQUIRE(test::start_up(test::driving(train), wired));
	test::release_brakes(train[0].physics());
}

} // namespace

TEST_CASE("NGS-3WE: the handle selects PSR and limits the run of both motor cars") {
	for (auto const *name : {"ew58-sa", "ew58-sb"}) {
		for (auto const &[handle, amps, limit] : {std::tuple{1, 225, 1}, {2, 225, 13}, {3, 360, 18}, {4, 455, 22}}) {
			CAPTURE(name);
			CAPTURE(handle);
			test::vehicle unit{motor(name)};
			auto &car{unit.physics()};
			start(car, handle);
			CHECK_FALSE(car.MinCurrentSwitch(true));
			CHECK(car.Imin() == amps);
			car.Im = amps;
			tick(car);
			CHECK(car.MainCtrlActualPos == 1);
			car.Im = amps - 1;
			advance(car, limit);
			tick(car);
			CHECK(car.MainCtrlActualPos == limit);
		}
	}
}

TEST_CASE("NGS-3WE: a single forward notch and a single step back to neutral") {
	test::vehicle unit{motor()};
	auto &car{unit.physics()};
	car.CabActive = 1;
	REQUIRE(car.DirectionForward());
	CHECK_FALSE(car.DirectionForward());
	CHECK(car.DirActive == 1);
	REQUIRE(car.DirectionBackward());
	CHECK(car.DirActive == 0);
	REQUIRE(car.DirectionBackward());
	CHECK(car.DirActive == -1);
}

TEST_CASE("NGS-3WE: catch-up takes one timed step per current check") {
	test::vehicle unit{motor()};
	auto &car{unit.physics()};
	start(car, 2);
	tick(car, 0.29);
	CHECK(car.MainCtrlActualPos == 1);
	tick(car, 0.02);
	CHECK(car.MainCtrlActualPos == 2);
	car.Im = -300;
	tick(car, 4.0);
	CHECK(car.MainCtrlActualPos == 2);
	car.SetMainCtrlPos(3);
	tick(car, 0.01);
	CHECK(car.MainCtrlActualPos == 3);
	tick(car, 0.01);
	CHECK(car.MainCtrlActualPos == 3);
}

TEST_CASE("NGS-3WE: finish the resistors on M and never back down under power") {
	for (auto const &[position, handle, end] : {std::tuple{1, 1, 1}, {2, 1, 13}, {8, 2, 13}, {15, 2, 15}, {17, 3, 18}, {20, 3, 20}, {22, 1, 22}}) {
		CAPTURE(position);
		CAPTURE(handle);
		test::vehicle unit{motor()};
		auto &car{unit.physics()};
		start(car);
		advance(car, position);
		car.SetMainCtrlPos(handle);
		car.Im = 470;
		tick(car);
		CHECK(car.MainCtrlActualPos == position);
		car.Im = 100;
		for (int i = 0; i < 22; ++i)
			tick(car);
		CHECK(car.MainCtrlActualPos == end);
		CHECK(car.lineContactors.IsClosed());
	}
}

TEST_CASE("NGS-3WE: both ways home within two seconds, SL cannot pick up on the way") {
	for (int position = 1; position <= 22; ++position) {
		CAPTURE(position);
		test::vehicle unit{motor()};
		auto &car{unit.physics()};
		start(car);
		advance(car, position);
		car.lineContactors.AdvanceSwitchTimer(20.0);
		car.SetMainCtrlPos(0);
		tick(car, 0.01);
		CHECK_FALSE(car.lineContactors.IsClosed());
		CHECK(car.MainCtrlActualPos == 0);
		CHECK(car.ngs3we.Position() == position);
		car.SetMainCtrlPos(4);
		int const steps{std::min(position - 1, 23 - position)};
		for (int i = 1; i <= steps; ++i) {
			tick(car, 0.18);
			CHECK_FALSE(car.lineContactors.IsClosed());
			int const next{position <= 11 ? position - i : position + i};
			CHECK(car.ngs3we.Position() == (next == 23 ? 1 : next));
			CHECK(car.Current(10.0, 3000.0) == 0.0);
			CHECK_FALSE(car.ResistorsFlag);
		}
		tick(car, 0.01);
		CHECK(car.lineContactors.IsClosed());
		CHECK(car.MainCtrlActualPos == 1);
	}
}

TEST_CASE("NGS-3WE: loss of the line breaker returns the shaft even with the handle up") {
	test::vehicle unit{motor()};
	auto &car{unit.physics()};
	start(car);
	advance(car, 12);
	car.lineBreaker.Open();
	tick(car, 0.01);
	REQUIRE_FALSE(car.lineContactors.IsClosed());
	for (int i = 0; i < 40; ++i)
		tick(car, 0.05);
	CHECK(car.ngs3we.Position() == 1);
	CHECK_FALSE(car.lineContactors.IsClosed());
	car.lineBreaker.Close();
	tick(car);
	CHECK(car.MainCtrlActualPos == 1);
}

TEST_CASE("NGS-3WE: EP cuts traction, both shafts must park for TUHEX and the handle must reset for traction") {
	test::consist train;
	prepare(train, 90.0);
	auto &front{train[0].physics()};
	auto &rear{train[2].physics()};
	test::drive(test::driving(train), wired, 20.0);
	REQUIRE_FALSE(front.protection.PressureSwitchTripped());
	REQUIRE_FALSE(rear.protection.PressureSwitchTripped());
	for (int i = 0; i < 4; ++i)
		REQUIRE(front.IncMainCtrl(1));
	// A later pickup at the rear leaves the two independent drums at different positions.
	rear.lineContactors.ForceOpen(true);
	train.run(0.65, wired);
	rear.lineContactors.ForceOpen(false);
	train.run(0.42, wired);
	REQUIRE(front.MainCtrlActualPos > rear.MainCtrlActualPos);
	REQUIRE(rear.MainCtrlActualPos == 2);
	CHECK(rear.Imin() == 455);
	front.BrakeLevelSet(3);
	train.step(wired);
	for (auto *car : {&front, &rear}) {
		CHECK_FALSE(car->lineContactors.IsClosed());
		CHECK_FALSE(car->brakes.electrodynamic.on);
		CHECK(car->Im == 0.0);
	}
	train.run(0.27, wired);
	CHECK(rear.ngs3we.AtHome());
	CHECK_FALSE(front.ngs3we.AtHome());
	CHECK_FALSE(rear.brakes.electrodynamic.on);
	train.run(3.0, wired);
	for (auto *car : {&front, &rear}) {
		CHECK(car->ngs3we.Position() == 1);
		CHECK(car->brakes.electrodynamic.on);
		CHECK(car->Im < 0.0);
	}
	front.BrakeLevelSet(front.brakes.driverValve->GetPos(bh_RP));
	train.run(5.0, wired);
	CHECK_FALSE(front.lineContactors.IsClosed());
	CHECK_FALSE(rear.lineContactors.IsClosed());
	while (front.MainCtrlPos() > 0)
		REQUIRE(front.DecMainCtrl(1));
	train.step(wired);
	REQUIRE(front.IncMainCtrl(1));
	train.run(0.2, wired);
	CHECK(front.lineContactors.IsClosed());
	CHECK(rear.lineContactors.IsClosed());
}

TEST_CASE("NGS-3WE: a three-car unit runs up from rest, coasts and notches up again at speed") {
	test::consist train;
	prepare(train, 0.0);
	auto &front{train[0].physics()};
	auto &rear{train[2].physics()};
	// Wait for the cold train to charge and release before judging the low-current start.
	for (int second = 0; second < 140 && (front.brakePipe.Pressure() < 4.9 || front.brakes.cylinderPressure > 0.1); ++second)
		test::drive(test::driving(train), wired, 1.0);
	REQUIRE(front.brakes.cylinderPressure <= 0.1);
	for (int const target : {1, 13, 18, 22}) {
		CAPTURE(target);
		REQUIRE(front.IncMainCtrl(1));
		for (int i = 0; i < 500 && (front.MainCtrlActualPos != target || rear.MainCtrlActualPos != target); ++i)
			train.run(0.1, wired);
		REQUIRE(front.MainCtrlActualPos == target);
		REQUIRE(rear.MainCtrlActualPos == target);
	}
	REQUIRE(front.Vel > 0.0);
	for (int i = 0; i < 4; ++i)
		REQUIRE(front.DecMainCtrl(1));
	train.step(wired);
	CHECK(front.Im == 0.0);
	for (int i = 0; i < 4; ++i)
		REQUIRE(front.IncMainCtrl(1));
	// From 22, one return step to home, then 21 normal 0.3 s steps at low current.
	train.run(0.18, wired);
	REQUIRE(front.MainCtrlActualPos == 1);
	for (int position = 2; position <= 22; ++position) {
		train.run(0.3, wired);
		CHECK(front.MainCtrlActualPos == position);
		CHECK(rear.MainCtrlActualPos == position);
	}
}

TEST_CASE("NGS-3WE: old EW58 definitions retain the two reverser settings") {
	test::vehicle unit{test::definition::fiz("ew58_v1/ew58-sa")};
	auto &car{unit.physics()};
	CHECK(car.Imin() == 360);
	CHECK(car.MinCurrentSwitch(true));
	CHECK(car.HighCurrentReverser());
	CHECK(car.Imin() == 455);
}

TEST_CASE("NGS-3WE: incomplete or incompatible definitions do not engage the new controller") {
	for (auto const &data : {motor().remove("Circuit", "IminMed"), motor().set("Circuit", "IminMed", 455), motor().set("Cntrl", "MCPN", 3),
	                         motor().set("Circuit", "IminLo", 0), motor().set("Circuit", "IminMedPos", 0), motor().set("Circuit", "IminHiPos", 3)}) {
		test::vehicle unit{data};
		CHECK_FALSE(unit->ngs3we.config.enabled);
		CHECK(unit->MinCurrentSwitch(true));
	}
}

TEST_CASE("NGS-3WE: a snapshot preserves a partial return step and the brake interlock") {
	test::vehicle unit{motor()};
	auto &car{unit.physics()};
	start(car);
	advance(car, 12);
	car.TUHEX_Active = true;
	tick(car, 0.1);
	car.TUHEX_Active = false;
	simulation::snapshot::record saved{"vehicle", car.Name};
	simulation::snapshot::capture_mover(saved, car);
	test::vehicle restored{motor()};
	simulation::snapshot::apply_mover(restored.physics(), saved);
	REQUIRE(restored->ngs3we.Position() == 12);
	tick(restored.physics(), 0.09);
	CHECK(restored->ngs3we.Position() == 13);
	tick(restored.physics(), 2.0);
	tick(restored.physics());
	CHECK(restored->ngs3we.AtHome());
	CHECK_FALSE(restored->lineContactors.IsClosed());
	CHECK(restored->ngs3we.TractionLocked());
}

TEST_CASE("PSR: the handle can select the three currents independently of the drum type") {
	test::vehicle unit{motor().remove("Cntrl", "CamshaftType").set("Circuit", "IminMedPos", 2).set("Circuit", "IminHiPos", 3)};
	auto &car{unit.physics()};
	CHECK_FALSE(car.ngs3we.config.enabled);
	start(car, 2);
	CHECK(car.Imin() == 360);
	CHECK_FALSE(car.MinCurrentSwitch(true));
	car.SetMainCtrlPos(3);
	CHECK(car.Imin() == 455);
	CHECK_FALSE(car.HighCurrentReverser());
	car.SetMainCtrlPos(1);
	CHECK(car.Imin() == 225);
}
