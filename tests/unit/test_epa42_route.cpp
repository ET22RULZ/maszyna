#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "physics/brakes.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <fstream>
#include <iomanip>
#include <ostream>
#include <sstream>

namespace
{
constexpr double stepSeconds{0.01};
constexpr double routeMetres{5000};

// Loaded mass from the 1976 train totals. Body dimensions of Bh 50 51 29-19 213-2.
// Keep the 93A running gear, resistance, brakes and couplers as explicit substitutes.
test::definition proxyCoach()
{
	auto coach{test::definition::fiz("11xa_v2/93a")};
	coach.set("Param", "M", 52000);
	coach.set("Dimensions", "L", 24.210).set("Dimensions", "H", 3.980).set("Dimensions", "W", 2.932);
	return coach;
}

void prepareTrain(test::consist &train, int const coaches)
{
	auto &engine{train.add(test::definition::source("docs/epa42_v1/epa42-psr.fiz"), 1)};
	auto const coach{proxyCoach()};
	for (int i = 0; i < coaches; ++i)
		train.add(coach, 0, Coupling::coupler | Coupling::brakeHose);
	engine.hold_main_reservoir(8);
	engine->BrakeLevelSet(engine->brakes.driverValve->GetPos(bh_RP));
	for (std::size_t i = 0; i < train.size(); ++i)
	{
		auto &car{train[i]};
		car.hold_brake_pipe(5);
		car->DecLocalBrakeLevel(LocalBrakePosNo);
		car->DecManualBrakeLevel(ManualBrakePosNo);
		car->SpringBrakeActivate(false);
	}
	train.run(180);
	engine->BatterySwitch(true, range_t::local);
	engine->CabActivisation();
	train.run(0.6);
	engine.hold_main_reservoir(-1);
	for (std::size_t i = 0; i < train.size(); ++i)
	{
		train[i].hold_brake_pipe(-1);
		CAPTURE(i);
		CAPTURE(train[i]->brakes.cylinderPressure);
		REQUIRE(train[i]->brakes.cylinderPressure < 0.01);
		REQUIRE(train[i]->Mass() == (i == 0 ? 64000 : 52000));
	}
	REQUIRE(engine->MainSwitch(true, range_t::local));
	REQUIRE(engine->DirectionForward());
}

struct Stop
{
	double metres{};
	double elapsed{};
	double energy{};
};

Stop runSection(int const coaches, double const brakeAt, std::ostream &out)
{
	test::reseed_random();
	test::consist train;
	prepareTrain(train, coaches);
	auto &cab{train[0].physics()};
	auto const &tail{train[coaches].physics()};
	auto const &pack{*cab.TractionPack()};
	auto const start{cab.DistCounter()};
	for (int i = 0; i < 14; ++i)
		REQUIRE(cab.IncMainCtrl(1));
	out << std::setprecision(12)
	    << "t_s;s_m;v_kmh;command;actual;Im_A;Ubat_V;Ibat_A;energy_kWh;Frail_kN;slip;pipe_bar;cylinder_bar;"
	       "tail_kmh;tail_bar;tail_cylinder_bar;brake;WS;trip;notch_end;SOC;gap_m;int_kWh;step_start_m;stationary_steps\n";
	bool returning{false}, braking{false};
	int moving{-1}, stopped{0}, last{-1};
	double integral{};
	for (int tick = 0; tick < 90000; ++tick)
	{
		auto const s{1000 * (cab.DistCounter() - start)};
		if (cab.SecuritySystem.is_blinking())
			cab.SecuritySystemReset();
		bool commandChanged{false};
		if (!returning && s >= routeMetres / 2)
		{
			for (int n = cab.MainCtrlPos(); n > 0; --n)
				REQUIRE(cab.DecMainCtrl(1));
			returning = true;
			commandChanged = true;
		}
		if (!braking && s >= brakeAt)
		{
			cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
			braking = true;
		}
		// Record the position used for force and current before the movement advances the camshaft.
		auto const notch{cab.MainCtrlActualPos};
		train.step();
		integral += pack.TerminalVoltage() * pack.Current() * stepSeconds / 3.6e6;
		if (moving < 0 && cab.V() > 0.00001)
			moving = tick;
		if (moving < 0 && tick > 500)
			FAIL("The train did not start");
		bool atRest{braking && std::abs(cab.V()) < 0.001};
		for (std::size_t i = 1; atRest && i < train.size(); ++i)
			atRest = std::abs(train[i]->V()) < 0.001;
		stopped = atRest ? stopped + 1 : 0;
		auto const distance{1000 * (cab.DistCounter() - start)};
		if (tick % 10 == 0 || last != notch || notch != cab.MainCtrlActualPos || commandChanged || tick < 600 || braking || cab.SlippingWheels())
		{
			out << (tick + 1) * stepSeconds << ';' << distance << ';' << cab.V() * 3.6 << ';' << cab.MainCtrlPos()
			    << ';' << notch << ';' << cab.Im << ';' << pack.TerminalVoltage() << ';' << pack.Current()
			    << ';' << pack.TakeSnapshot().deliveredKwh << ';' << cab.RailTractionForce() / 1000 << ';' << cab.SlippingWheels()
			    << ';' << cab.brakePipe.Pressure() << ';' << cab.brakes.cylinderPressure << ';' << tail.V() * 3.6
			    << ';' << tail.brakePipe.Pressure() << ';' << tail.brakes.cylinderPressure << ';' << braking
			    << ';' << cab.lineBreaker.IsClosed() << ';' << static_cast<int>(pack.TripReason()) << ';' << cab.MainCtrlActualPos
			    << ';' << pack.StateOfCharge() << ';' << train.gap(0) << ';' << integral << ';' << s << ';' << stopped << '\n';
		}
		last = notch;
		if (!cab.lineBreaker.IsClosed() || pack.TripReason() != physics::StoragePort::Trip::none || cab.FuseFlag)
			FAIL("Traction supply interrupted");
		if (stopped >= 100)
		{
			CHECK(pack.TakeSnapshot().deliveredKwh == doctest::Approx(integral).epsilon(1e-8));
			CHECK(cab.MainCtrlActualPos == 0);
			CHECK_FALSE(cab.lineContactors.IsClosed());
			CHECK(tail.brakes.cylinderPressure > 0.1);
			CHECK(cab.CatenaryCurrent() == 0);
			CHECK(pack.Current() == 0);
			for (std::size_t i = 1; i < train.size(); ++i)
				CHECK(std::abs(train.gap(i - 1)) < 0.5);
			return {distance, (tick + 2 - stopped - moving) * stepSeconds, integral};
		}
	}
	FAIL("The train did not stop");
	return {};
}

// Locate the service brake application using only the distance to the stop marker.
// Replay the same train from rest, with identical driver inputs until braking.
// The published times, currents and energy never enter the driving logic.
void verifyRoute(int const coaches)
{
	CAPTURE(coaches);
	double brakeAt{routeMetres - 300};
	for (int attempt = 0; attempt < 6; ++attempt)
	{
		std::ostringstream trace;
		auto const stop{runSection(coaches, brakeAt, trace)};
		auto const remaining{routeMetres - stop.metres};
		if (std::abs(remaining) <= 0.5)
		{
			std::ofstream out{std::format("epa42-5km-{}.csv", coaches)};
			REQUIRE(out.is_open());
			out << trace.str();
			out.close();
			REQUIRE(out.good());
			MESSAGE(std::format("{} coaches, {:.2f} m, {:.2f} s from movement, {:.4f} kWh at pack terminals",
			                    coaches, stop.metres, stop.elapsed, stop.energy));
			return;
		}
		brakeAt += remaining;
		REQUIRE(brakeAt > routeMetres / 2);
		REQUIRE(brakeAt < routeMetres);
	}
	FAIL("The train did not stop within half a metre of the 5 km marker");
}
} // namespace

// Opt-in as for the ST44 charts. Run the four-coach check first, then the remaining consists.
TEST_CASE("EPA42 route: 5 km with four coaches" * doctest::skip())
{
	verifyRoute(4);
}

TEST_CASE("EPA42 route: 5 km with two coaches" * doctest::skip())
{
	verifyRoute(2);
}

TEST_CASE("EPA42 route: 5 km with three coaches" * doctest::skip())
{
	verifyRoute(3);
}

TEST_CASE("EPA42 route: 5 km with five coaches" * doctest::skip())
{
	verifyRoute(5);
}

TEST_CASE("EPA42 route: 5 km with six coaches" * doctest::skip())
{
	verifyRoute(6);
}
