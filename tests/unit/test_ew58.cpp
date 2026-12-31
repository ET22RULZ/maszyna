#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

#include <algorithm>
#include <array>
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

namespace {

test::definition weighedMotor(std::string_view const name = "ew58-sa") {
	return motor(name).set("Circuit", "PSRLoadReduction", 0.18).set("Circuit", "TUHEXLoadReduction", 0.25);
}

void checkTuhex(physics::Vehicle &car, int const stage, double const expected) {
	car.TUHEX_StageActual = stage;
	for (int step = 0; step < 3; ++step) {
		car.SeriesMotorDynamicBrake(0.01);
		CHECK(car.TuhexCurrentTarget() == doctest::Approx(expected));
	}
}

} // namespace

TEST_CASE("EW58: each PSR and TUHEX stage uses the same local weighing, once per target") {
	for (auto const &[passengers, low, medium, high, factor] : {std::tuple{0.f, 185, 295, 373, 0.75}, {110.f, 205, 328, 414, 0.875},
	                                                           {220.f, 225, 360, 455, 1.0}, {250.f, 225, 360, 455, 1.0}}) {
		CAPTURE(passengers);
		test::vehicle unit{weighedMotor(), 30.0};
		auto &car{unit.physics()};
		car.SetLoadAmount(passengers);
		car.update_doors(0.01);
		car.SetMainCtrlPos(2);
		CHECK(car.Imin() == low);
		car.SetMainCtrlPos(3);
		CHECK(car.Imin() == medium);
		car.SetMainCtrlPos(4);
		CHECK(car.Imin() == high);
		checkTuhex(car, 1, 365.0 * factor);
		checkTuhex(car, 2, 500.0 * factor);
		checkTuhex(car, 3, 610.0 * factor);
		checkTuhex(car, 0, 0.0);
	}
}

TEST_CASE("EW58: only an open door at rest renews the weighing, which survives a save") {
	test::vehicle unit{weighedMotor()};
	auto &car{unit.physics()};
	car.update_doors(0.01);
	car.LoadStep(110.f);
	car.update_doors(0.01);
	CHECK(car.Imin() == 185);
	auto &left{car.Doors.instances[VehicleSide::left]};
	left.position = car.Doors.range;
	car.SetSpeedForTest(10.0);
	car.update_doors(0.01);
	REQUIRE(left.is_open);
	CHECK(car.Imin() == 185);
	car.SetSpeedForTest(0.0);
	car.update_doors(0.01);
	CHECK(car.Imin() == 205);
	left.position = 0.f;
	car.LoadStep(110.f);
	car.update_doors(0.01);
	CHECK(car.Imin() == 205);
	simulation::snapshot::record saved{"vehicle", car.Name};
	simulation::snapshot::capture_mover(saved, car);
	test::vehicle restored{weighedMotor()};
	simulation::snapshot::apply_mover(restored.physics(), saved);
	restored->update_doors(0.01);
	CHECK(restored->Imin() == 205);
	checkTuhex(restored.physics(), 2, 437.5);
	restored->Doors.instances[VehicleSide::right].position = restored->Doors.range;
	restored->update_doors(0.01);
	CHECK(restored->Imin() == 225);
	checkTuhex(restored.physics(), 2, 500.0);
}

TEST_CASE("EW58: independent motor car loads determine which drum can advance at the same current") {
	test::vehicle front{weighedMotor()};
	test::vehicle rear{weighedMotor("ew58-sb")};
	rear->SetLoadAmount(rear->MaxLoad());
	for (auto *car : {&front.physics(), &rear.physics()}) {
		car->update_doors(0.01);
		start(*car);
		car->Im = 373.0;
		tick(*car);
	}
	CHECK(front->MainCtrlActualPos == 1);
	CHECK(rear->MainCtrlActualPos == 2);
	front->Im = 372.0;
	tick(front.physics());
	CHECK(front->MainCtrlActualPos == 2);
	checkTuhex(front.physics(), 3, 457.5);
	checkTuhex(rear.physics(), 3, 610.0);
}

TEST_CASE("EW58: missing or invalid reductions leave the corresponding setting unchanged") {
	for (auto const &data : {motor(), weighedMotor().set("Load", "MaxLoad", 0),
	                         weighedMotor().set("Circuit", "PSRLoadReduction", 1).set("Circuit", "TUHEXLoadReduction", -0.1)}) {
		test::vehicle unit{data};
		CHECK(unit->Imin() == 225);
		checkTuhex(unit.physics(), 2, 500.0);
	}
	test::vehicle psrOnly{weighedMotor().remove("Circuit", "TUHEXLoadReduction")};
	CHECK(psrOnly->Imin() == 185);
	checkTuhex(psrOnly.physics(), 2, 500.0);
	test::vehicle brakeOnly{weighedMotor().remove("Circuit", "PSRLoadReduction")};
	CHECK(brakeOnly->Imin() == 225);
	checkTuhex(brakeOnly.physics(), 2, 375.0);
}

TEST_CASE("EW58: a mixed load changes the two field currents under the same EP command") {
	test::consist train;
	train.add(weighedMotor(), 1, test::consist::full_coupling, 90.0);
	train.add(test::definition::fiz("ew58_v1/ew58-d"), 0, test::consist::full_coupling, 90.0);
	train.add(weighedMotor("ew58-sb"), 0, test::consist::full_coupling, 90.0);
	auto &front{train[0].physics()};
	auto &rear{train[2].physics()};
	auto const emptyMass{rear.TotalMass()};
	// The test runner has no scenery weights table. Use the DTR passenger mass
	// instead of the default tonne per piece when computing both car masses.
	auto const added{simulation::Weights.try_emplace("passengers", 70.f).second};
	auto const middleLoaded{train[1]->AssignLoad("passengers", 110.f)};
	auto const rearLoaded{rear.AssignLoad("passengers", 220.f)};
	if (added)
		simulation::Weights.erase("passengers");
	REQUIRE(middleLoaded);
	REQUIRE(rearLoaded);
	REQUIRE(rear.TotalMass() - emptyMass == doctest::Approx(15400.0));
	REQUIRE(test::start_up(test::driving(train), wired));
	test::release_brakes(front);
	test::drive(test::driving(train), wired, 20.0);
	front.BrakeLevelSet(3.5); // EP 14: first notch of ED II
	train.run(4.0, wired);
	REQUIRE(front.brakes.electrodynamic.on);
	REQUIRE(rear.brakes.electrodynamic.on);
	CHECK(front.TuhexCurrentTarget() == 375.0);
	CHECK(rear.TuhexCurrentTarget() == 500.0);
	CHECK(front.Vadd < rear.Vadd);
	CHECK(front.Im < 0.0);
	CHECK(rear.Im < front.Im);
}

TEST_CASE("EW58: an old save without a weighing starts from the restored load") {
	test::vehicle old{motor()};
	old->SetLoadAmount(110.f);
	simulation::snapshot::record saved{"vehicle", old->Name};
	simulation::snapshot::capture_mover(saved, old.physics());
	REQUIRE_FALSE(saved.has("weighedload"));
	test::vehicle restored{weighedMotor()};
	restored->update_doors(0.01);
	simulation::snapshot::apply_mover(restored.physics(), saved);
	CHECK(restored->Imin() == 205);
	checkTuhex(restored.physics(), 2, 437.5);
}

namespace {

test::definition protectedMotor(std::string_view const name = "ew58-sa") {
	// The old Sb fixture spells the front interface CControlType. Use the actual EW58 jumper.
	return weighedMotor(name).set("BuffCoupl1", "ControlType", "ew58").set("Wheels", "AdhesionModel", "Polach").set("Circuit", "ELUPPResistance", 6.324);
}

constexpr std::array rolling{0., 0., 0., 0.};
constexpr std::array spinning{0., 0., 1.2, 0.};

void addUnit(test::consist &train, CouplingSet const link, double const speed = 0.0) {
	train.add(protectedMotor(), train.size() == 0 ? 1 : 0, link, speed);
	train.add(test::definition::fiz("ew58_v1/ew58-d"), 0, test::consist::full_coupling, speed);
	train.add(protectedMotor("ew58-sb"), 0, test::consist::full_coupling, speed);
}

constexpr auto jumper{Coupling::control | Coupling::coupler | Coupling::brakeHose | Coupling::mainHose};

} // namespace

TEST_CASE("ELUPP: only a protected four-axle NGS motor car compares the pickups") {
	for (auto const &data : {weighedMotor(), protectedMotor().remove("Wheels", "AdhesionModel"),
	                         protectedMotor().remove("Cntrl", "CamshaftType"), protectedMotor().set("Circuit", "ELUPPResistance", -1.0),
	                         protectedMotor().set("Circuit", "ELUPPResistance", 0.0)}) {
		test::vehicle unit{data};
		CHECK_FALSE(unit->elupp.Enabled());
		unit->elupp.Update(0.2, 110., 20., spinning, true);
		CHECK_FALSE(unit->Wire124());
	}
}

TEST_CASE("ELUPP: four CUP pickups in either direction, time to respond and supply limits") {
	for (double const direction : {-1., 1.}) {
		for (std::size_t axle = 0; axle < rolling.size(); ++axle) {
			physics::Elupp relay;
			relay.config.resistance = 1.;
			auto slips{rolling};
			slips[axle] = -1.1 * direction;
			relay.Update(0.2, 110., 10. * direction, slips, false);
			CHECK_FALSE(relay.ContactClosed());
			slips[axle] = -(4. / 3.6) * direction;
			relay.Update(0.12, 82., 10. * direction, slips, false);
			CHECK_FALSE(relay.ContactClosed());
			relay.Update(0.005, 121., 10. * direction, slips, false);
			CHECK(relay.ContactClosed());
			CHECK_FALSE(relay.MinimumCurrent());
			relay.Update(0.2, 81., 10. * direction, slips, false);
			CHECK_FALSE(relay.ContactClosed());
			relay.Update(0.2, 122., 10. * direction, slips, false);
			CHECK_FALSE(relay.ContactClosed());
		}
	}
}

TEST_CASE("ELUPP: common acceleration or deceleration trips even at equal wheel speeds") {
	for (double const acceleration : {-2., 2.}) {
		physics::Elupp relay;
		relay.config.resistance = 1.;
		relay.Update(0.25, 110., 20., rolling, true);
		CHECK_FALSE(relay.ContactClosed());
		relay.Update(0.125, 110., 20. + acceleration * 0.125, rolling, true);
		CHECK(relay.ContactClosed());
		relay.Update(0.01, 110., 20. + acceleration * 0.125, rolling, true);
		CHECK_FALSE(relay.ContactClosed());
		CHECK(relay.MinimumCurrent());
	}
}

TEST_CASE("ELUPP: SPR can only restore the bypassed part of sections 0-R1 and R1-R2") {
	for (auto const *name : {"ew58-sa", "ew58-sb"}) {
		for (auto const &[position, expected] : {std::pair{1, 17.001}, std::pair{2, 17.001}, std::pair{3, 13.897},
		                                        std::pair{13, 6.324}, std::pair{22, 6.324}}) {
			CAPTURE(name);
			CAPTURE(position);
			test::vehicle unit{protectedMotor(name)};
			auto &car{unit.physics()};
			start(car);
			advance(car, position);
			auto const before{car.Current(10., 3000.)};
			REQUIRE(before > 0.);
			car.elupp.Update(0.13, 110., 20., spinning, true);
			REQUIRE(car.Wire124());
			CHECK(car.elupp.MinimumCurrent());
			auto const slipping{car.Current(10., 3000.)};
			CHECK(slipping == doctest::Approx(car.SeriesMotorCurrent(10., 3000., expected + car.CircuitRes, 4)));
			CHECK(car.ResistorsFlag);
			car.Im = 0.;
			tick(car);
			CHECK(car.MainCtrlActualPos == position);
			car.elupp.Update(0.01, 110., 20., rolling, true);
			car.elupp.Update(0.01, 110., 20., rolling, true);
			CHECK_FALSE(car.Wire124());
			CHECK(car.Current(10., 3000.) == doctest::Approx(before));
			CHECK(car.ResistorsFlag == (position < 13));
		}
	}
}

TEST_CASE("ELUPP: 165 inserts R1 locally and PPP releases only after a low-current PSR operation") {
	test::consist train;
	addUnit(train, jumper);
	addUnit(train, jumper);
	auto &source{train[5].physics()};
	start(source);
	advance(source, 13);
	auto const before{source.Current(10., 3000.)};
	REQUIRE(before > 0.);
	REQUIRE_FALSE(source.ResistorsFlag);
	source.elupp.Update(0.13, 110., 20., spinning, true);
	CHECK(source.Current(10., 3000.) < before);
	CHECK(source.ResistorsFlag);
	CHECK(source.Imin() == 185);
	source.Im = 0.;
	tick(source);
	CHECK(source.MainCtrlActualPos == 13);
	CHECK(source.lineContactors.IsClosed());
	for (int const index : {0, 2, 3}) {
		auto &other{train[index].physics()};
		REQUIRE(other.Wire124());
		CHECK_FALSE(other.SlippingWheels());
		start(other);
		CHECK(other.Imin() == 373);
		other.Im = 300.;
		tick(other);
		CHECK(other.MainCtrlActualPos == 2);
	}
	source.elupp.Update(0.01, 110., 20., rolling, true);
	source.elupp.Update(0.01, 110., 20., rolling, true);
	CHECK_FALSE(source.Wire124());
	CHECK_FALSE(train[0]->Wire124());
	CHECK(source.Current(10., 3000.) == doctest::Approx(before));
	CHECK_FALSE(source.ResistorsFlag);
	source.Im = 185.;
	tick(source);
	CHECK(source.MainCtrlActualPos == 13);
	CHECK(source.Imin() == 185);
	source.Im = 184.;
	tick(source);
	CHECK(source.MainCtrlActualPos == 14);
	CHECK(source.Imin() == 373);
}

TEST_CASE("ELUPP: wire 124 is a live OR through D and control jumpers with no feedback") {
	test::consist train;
	addUnit(train, jumper);
	addUnit(train, jumper);
	addUnit(train, jumper);
	auto &first{train[0]->elupp};
	auto &last{train[8]->elupp};
	last.Update(0.13, 110., 10., spinning, false);
	for (std::size_t i = 0; i < train.size(); ++i)
		CHECK(train[i]->Wire124());
	first.Update(0.13, 110., 10., spinning, true);
	last.Update(0.01, 0., 10., rolling, false);
	CHECK(train[8]->Wire124());
	first.Update(0.01, 0., 10., rolling, true);
	CHECK_FALSE(train[8]->Wire124());
	CHECK_FALSE(train[0]->Wire124());
	last.Update(0.13, 110., 10., spinning, false);
	train[5]->Couplers[VehicleEnd::rear].CouplingFlag = Coupling::coupler;
	CHECK_FALSE(train[0]->Wire124());
	CHECK(train[6]->Wire124());
	train[5]->Couplers[VehicleEnd::rear].CouplingFlag = jumper;
	CHECK(train[0]->Wire124());
	train[6]->Couplers[VehicleEnd::front].control_type = "en57";
	CHECK_FALSE(train[0]->Wire124());
	CHECK_FALSE(train[8]->elupp.MinimumCurrent());
}

TEST_CASE("ELUPP: remote 124 caps excitation, leaves the EP stage, target and ED resistance alone") {
	test::consist train;
	addUnit(train, jumper, 75.);
	addUnit(train, jumper, 75.);
	auto &source{train[5].physics()};
	auto &front{train[0].physics()};
	source.elupp.Update(0.13, 110., 20., spinning, false);
	REQUIRE(front.Wire124());
	front.lowVoltage.Set110vAvailableForTest(true);
	train[2]->lowVoltage.Set110vAvailableForTest(true);
	for (auto *car : {&front, &train[2].physics()}) {
		car->lineBreaker.Close();
		car->brakes.electrodynamic.emuWorking = true;
		car->TUHEX_Active = true;
		car->TUHEX_StageActual = 3;
	}
	front.brakes.electrodynamic.resistance = front.brakes.electrodynamic.resistance1;
	auto const resistance{front.brakes.electrodynamic.resistance};
	front.Vadd = 280.;
	REQUIRE(front.Current(10., 3000.) < 0.);
	front.SeriesMotorDynamicBrake(0.);
	CHECK(front.Vadd == 140.);
	CHECK(front.TUHEX_StageActual == 3);
	CHECK(front.TuhexCurrentTarget() == 457.5);
	CHECK(front.brakes.electrodynamic.on);
	CHECK(front.brakes.electrodynamic.resistance == resistance);
	front.Vadd = 90.;
	front.Current(10., 3000.);
	CHECK(front.Vadd == 90.);
	source.elupp.Update(0.01, 0., 20., rolling, false);
	front.Vadd = 240.;
	front.Current(10., 3000.);
	CHECK(front.Vadd == 240.);
}

TEST_CASE("ELUPP: snapshot resumes the delay, then the low PSR hold independently of 124") {
	test::vehicle unit{protectedMotor()};
	start(unit.physics());
	unit->elupp.Update(0.1, 110., 10., spinning, true);
	simulation::snapshot::record saved{"vehicle", unit->Name};
	simulation::snapshot::capture_mover(saved, unit.physics());
	test::vehicle restored{protectedMotor()};
	simulation::snapshot::apply_mover(restored.physics(), saved);
	CHECK_FALSE(restored->Wire124());
	restored->elupp.Update(0.025, 110., 10., spinning, true);
	REQUIRE(restored->Wire124());
	restored->elupp.Update(0.01, 110., 10., rolling, true);
	restored->elupp.Update(0.01, 110., 10., rolling, true);
	simulation::snapshot::record held{"vehicle", restored->Name};
	simulation::snapshot::capture_mover(held, restored.physics());
	simulation::snapshot::apply_mover(unit.physics(), held);
	CHECK_FALSE(unit->Wire124());
	CHECK(unit->Imin() == 185);
	unit->SetMainCtrlPos(0);
	tick(unit.physics());
	unit->SetMainCtrlPos(4);
	CHECK(unit->Imin() == 373);
}

TEST_CASE("ELUPP: a wheelset slide reaches four TUHEX regulators through two units in multiple") {
	test::consist train;
	addUnit(train, jumper, 45.);
	addUnit(train, jumper, 45.);
	REQUIRE(test::start_up(test::driving(train), wired));
	auto &front{train[0].physics()};
	auto &rear{train[5].physics()};
	test::release_brakes(front);
	test::drive(test::driving(train), wired, 20.0);
	front.BrakeLevelSet(4.5); // EP 18: first notch of ED III
	train.run(3.0, wired);
	REQUIRE_FALSE(front.Wire124());
	for (int const index : {0, 2, 3, 5}) {
		REQUIRE(train[index]->brakes.electrodynamic.on);
		REQUIRE(train[index]->Vadd > 140.);
	}
	// Supply a sustained slide to the actual wheel solver on the rear car.
	for (int step = 0; step < 15; ++step) {
		rear.WheelsetsForTest().RestoreSlips(std::array{0., 0., -5., 0.});
		train.step(wired);
	}
	for (int const index : {0, 2, 3, 5}) {
		CAPTURE(index);
		CHECK(train[index]->elupp.ContactClosed() == (index == 5));
		CHECK(train[index]->Wire124());
		CHECK(train[index]->Vadd <= 140.);
		CHECK(train[index]->brakes.electrodynamic.on);
	}
	train.run(2.0, wired);
	for (int const index : {0, 2, 3, 5}) {
		CHECK_FALSE(train[index]->Wire124());
		CHECK(train[index]->Vadd > 140.);
	}
}

TEST_CASE("FVE408: EP 1 opens SL without ED, NH changes stage on both motor cars") {
	test::consist train;
	prepare(train, 75.0);
	auto &front{train[0].physics()};
	auto &rear{train[2].physics()};
	REQUIRE(front.IncMainCtrl(1));
	train.run(1.0, wired);
	REQUIRE(front.lineContactors.IsClosed());
	REQUIRE(rear.lineContactors.IsClosed());
	front.BrakeLevelSet(0.25);
	train.step(wired);
	for (auto const *car : {&front, &rear}) {
		CHECK_FALSE(car->lineContactors.IsClosed());
		CHECK_FALSE(car->TUHEX_Active);
		CHECK_FALSE(car->brakes.electrodynamic.on);
	}
	for (int step = 1; step <= 20; ++step) {
		CAPTURE(step);
		front.BrakeLevelSet(step * 0.25);
		train.step(wired);
		int const stage{(step >= 2) + (step >= 14) + (step >= 18)};
		CHECK(front.TUHEX_StageActual == stage);
		CHECK(rear.TUHEX_StageActual == stage);
	}
	front.BrakeLevelSet(6);
	train.step(wired);
	CHECK_FALSE(front.TUHEX_Active);
	CHECK_FALSE(rear.TUHEX_Active);
}

TEST_CASE("FVE408: EP 1 still brakes the trailer above the ED blending speed") {
	test::consist train;
	prepare(train, 75.0);
	auto &front{train[0].physics()};
	auto &trailer{train[1].physics()};
	train.run(5.0, wired);
	REQUIRE(trailer.Vel > trailer.brakes.emuDynamic.epMaxSpeed);
	REQUIRE(trailer.brakes.cylinderPressure < 0.05);
	front.BrakeLevelSet(0.25);
	train.run(3.0, wired);
	CHECK_FALSE(front.TUHEX_Active);
	auto const epOnlyPressure{trailer.brakes.cylinderPressure};
	CHECK(epOnlyPressure > 0.05);
	front.BrakeLevelSet(0.5);
	train.run(4.0, wired);
	CHECK(front.TUHEX_Active);
	CHECK(trailer.Vel > trailer.brakes.emuDynamic.epMaxSpeed);
	CHECK(trailer.brakes.cylinderPressure < epOnlyPressure);
}
