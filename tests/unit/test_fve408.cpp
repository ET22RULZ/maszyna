#include "stdafx.h"
#include "doctest.h"
#include "physics/brakes.h"
#include "input/fve408detent.h"
#include "vehicle.h"
#include "utilities/globalsimulation.h"

TEST_CASE("FVE408: NH contacts and proportional EP1 demand at all 21 positions") {
	TFVE408 valve;
	valve.Init(5.0);
	for (int step = 0; step <= 20; ++step) {
		CAPTURE(step);
		CHECK(valve.GetPF(step / 4.0, 5.0, 8.0, 0.01, 0.0) == 0.0);
		int const stage{(step >= 2) + (step >= 14) + (step >= 18)};
		CHECK(static_cast<int>(valve.GetEP()) == stage);
		CHECK(valve.GetEP() - stage == doctest::Approx(step / 20.0));
	}
	valve.GetPF(6, 4, 8, 0.01, 0);
	CHECK(valve.GetEP() == 0);
}

TEST_CASE("FVE408: the two ports open linearly either side of lap, with emergency only at the end") {
	TFVE408 valve;
	valve.Init(5.0);
	auto const flow = [&valve](double pos) { return valve.GetPF(pos, 4.0, 8.0, 0.01, 0.0); };
	double const filling{flow(6)};
	double const emergency{flow(9)};
	REQUIRE(filling < 0);
	REQUIRE(emergency > 0);
	CHECK(flow(0) == filling);
	CHECK(flow(5) == filling);
	CHECK(flow(7) == 0.0);
	CHECK(flow(10) == 0.0);
	for (int i = 1; i < 20; ++i) {
		double const fraction{i / 20.0};
		CAPTURE(fraction);
		CHECK(flow(7 - fraction) == doctest::Approx(filling * fraction));
		CHECK(flow(7 + 2 * fraction) == doctest::Approx(emergency * fraction));
		CHECK(valve.GetEP() == 0);
	}
	CHECK(valve.GetPF(6.5, 5.0, 8.0, 0.01, 0) == 0);
	CHECK(valve.GetPF(6.5, 4.0, 3.0, 0.01, 0) == 0);
}

TEST_CASE("FVE408: one press covers one range, including the return from an intermediate opening") {
	fve408::KeyDetent key;
	double pos{0.0};
	auto const move = [&key, &pos](bool up, bool press, double amount) {
		pos = key.Move(pos, up, press, amount);
		return pos;
	};
	CHECK(move(true, true, 0) == 0.25);
	CHECK(move(true, false, 0.125) == 0.25);
	CHECK(move(true, false, 0.125) == 0.5);
	for (int n = 3; n <= 20; ++n)
		CHECK(move(true, false, 0.25) == n * 0.25);
	CHECK(move(true, false, 20) == 5);
	CHECK(move(true, true, 0) == 6);
	CHECK(move(true, false, 20) == 6);
	CHECK(move(true, true, 0.4) == 6.4);
	CHECK(move(true, false, 20) == 7);
	CHECK(move(true, false, 20) == 7);
	CHECK(move(true, true, 0) == 7);
	CHECK(move(true, false, 1.5) == 8.5);
	CHECK(move(false, true, 5) == 7);
	CHECK(move(false, false, 1) == 7);
	CHECK(move(false, true, 0.4) == 6.6);
	CHECK(move(false, false, 2) == 6);
	CHECK(move(false, false, 5) == 6);
	CHECK(move(false, true, 1) == 5);
	CHECK(move(false, false, 5) == 5);
	CHECK(move(false, true, 0) == 4.75);
	CHECK(move(false, false, 20) == 0);
	CHECK(key.Move(7, true, true, 20) == 9);
	CHECK(key.Move(9, true, false, 20) == 9);
	CHECK(key.Move(9, false, true, 20) == 7);
	CHECK(key.Move(10, false, true, 20) == 10);
}

TEST_CASE("FVE408: a continuous controller snaps only the NH steps and the gaps between ranges") {
	test::vehicle unit{test::definition::fiz("ew58_v1/ew58-sa"), 0.0, "test", 1};
	auto const set = [&unit](double requested) {
		unit->BrakeLevelSet(requested);
		CHECK(unit->brakes.HandlePositionReal() == unit->brakes.HandlePositionSmooth());
		return unit->brakes.HandlePositionReal();
	};
	CHECK(set(0.27) == 0.25);
	CHECK(set(3.43) == 3.5);
	CHECK(set(5.3) == 5);
	CHECK(set(5.9) == 6);
	CHECK(set(6.34) == 6.34);
	CHECK(set(7.81) == 7.81);
	CHECK(set(8.99) == 8.99);
	CHECK_FALSE(unit->brakes.AtEmergency());
	CHECK(set(9.2) == 9);
	CHECK(unit->brakes.AtEmergency());
	CHECK(set(9.8) == 10);
	CHECK_FALSE(unit->brakes.AtEmergency());
}

TEST_CASE("FVE408: a larger opening changes pipe pressure faster on the same car") {
	auto const pipe = [](double position) {
		test::vehicle unit{test::definition::fiz("ew58_v1/ew58-sa"), 0.0, "test", 1};
		unit.hold_main_reservoir(8.0);
		unit->BrakeLevelSet(6);
		unit.run(20.0);
		unit->BrakeLevelSet(8);
		unit.run(0.8);
		unit->BrakeLevelSet(position);
		unit.run(0.25);
		return unit->brakePipe.Pressure();
	};
	auto const lap{pipe(7)};
	auto const slowFill{pipe(6.75)};
	auto const slowExhaust{pipe(7.5)};
	CHECK(pipe(6) > slowFill);
	CHECK(slowFill > lap);
	CHECK(lap > slowExhaust);
	CHECK(slowExhaust > pipe(8));
	CHECK(pipe(8) > pipe(9));
}

TEST_CASE("FVE408: the global compatibility setting retains the old pressure and EP steps") {
	auto const before{Global.legacyFve408};
	Global.legacyFve408 = true;
	TFVE408 valve;
	valve.Init(5.0);
	valve.GetPF(3, 5, 8, 0.01, 0);
	CHECK(valve.GetEP() == doctest::Approx(2.64));
	CHECK(valve.GetPF(6.75, 4, 8, 0.01, 0) == 0.0);
	auto const full{valve.GetPF(9, 4, 8, 0.01, 0)};
	CHECK(valve.GetPF(8.75, 4, 8, 0.01, 0) == full);
	Global.legacyFve408 = before;
}

TEST_CASE("FVE408: a fast mouse drag cannot skip a detent") {
	CHECK(fve408::Drag(0, 9.5) == 5);
	CHECK(fve408::Drag(5, 9) == 6);
	CHECK(fve408::Drag(6, 9) == 7);
	CHECK(fve408::Drag(6.5, 6.25) == 6.25);
	CHECK(fve408::Drag(7, 8.125) == 8.125);
	CHECK(fve408::Drag(8.5, 0) == 7);
	CHECK(fve408::Drag(7, 0) == 6);
	CHECK(fve408::Drag(6, 0) == 5);
	CHECK(fve408::Drag(5, 0) == 0);
	CHECK(fve408::Drag(9, 10) == 9);
}
