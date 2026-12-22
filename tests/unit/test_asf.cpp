#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include <array>
#include <cmath>
#include <cstddef>

namespace
{
constexpr double stepSeconds{0.01};

void energize(test::vehicle &engine, bool const reverse)
{
	REQUIRE(engine->TractionPack() != nullptr);
	engine->BatterySwitch(true, range_t::local);
	engine->CabActivisation();
	engine.run(0.6);
	REQUIRE(engine->MainSwitch(true, range_t::local));
	REQUIRE((reverse ? engine->DirectionBackward() : engine->DirectionForward()));
}

// Hold a prescribed operating point on a dynamometer. No wheel slip or controller timing.
void selectNotch(physics::Vehicle &cab, int const position, double const speed)
{
	cab.SetMainCtrlPos(position);
	cab.MainCtrlActualPos = position;
	cab.lineContactors.Close();
	cab.SetSpeedForTest(speed);
}

void checkCurrent(physics::Vehicle const &cab, int const position, double const previousAh)
{
	auto const &pack{*cab.TractionPack()};
	auto const branches{position <= 6 ? 1 : 2};
	auto const parallel{position <= 3 ? 2 : 1};
	CHECK(pack.TripReason() == physics::StoragePort::Trip::none);
	CHECK_FALSE(cab.FuseFlag);
	CHECK(pack.Current() == doctest::Approx(branches * std::abs(cab.Im)));
	REQUIRE(pack.LastPoint().sections.size() == 2);
	auto const perSection{pack.Current() / parallel};
	for (std::size_t i = 0; i < 2; ++i)
	{
		auto const &section{pack.LastPoint().sections[i]};
		CHECK(section.current == doctest::Approx(perSection));
		CHECK(section.terminalVoltage == doctest::Approx(pack.TerminalVoltage() * parallel / 2));
		CHECK(std::abs(previousAh - pack.Section(i).chargeAh - perSection * stepSeconds / 3600) < 1e-9);
	}
}
} // namespace

TEST_CASE("ASF: two 7 Pz 455 sections supply nine GNFB positions in either direction")
{
	for (bool const reverse : {false, true})
	{
		CAPTURE(reverse);
		test::vehicle engine{test::definition::source("docs/asf_v1/asf.fiz"), 0.0, "test", 1};
		energize(engine, reverse);
		auto &cab{engine.physics()};
		auto const &pack{*cab.TractionPack()};
		REQUIRE(pack.SectionCount() == 2);
		CHECK(pack.config.cellsPerSection == 28);
		CHECK(pack.config.capacityAh == 455);
		CHECK(cab.NPoweredAxles() == 2);
		CHECK(cab.Vmax() == 6);
		CHECK(pack.RemainingCapacityAh(cab.TractionBatteryConnection()) == doctest::Approx(910));

		constexpr std::array speeds{0., 0., 0.25, 0.5, 0.75, 1., 1.25, 2., 2.5, 2.8};
		constexpr std::array currents{0., 62.51, 62.53, 76.55, 66.79, 74.89, 91.84, 82.64, 86.01, 98.53};
		int const sign{reverse ? -1 : 1};
		for (int position = 1; position <= 9; ++position)
		{
			CAPTURE(position);
			auto const previousAh{pack.Section(0).chargeAh};
			selectNotch(cab, position, sign * speeds[position]);
			CHECK(cab.TractionBatteryConnection().sectionsInSeries == (position <= 3 ? 1 : 2));
			CHECK(cab.RList[position].ScndAct == (position - 1) % 3);
			cab.TractionForce(stepSeconds);
			CHECK(std::abs(sign * cab.Im - currents[position]) < 0.10);
			CHECK(sign * cab.Ft() > 0);
			checkCurrent(cab, position, previousAh);
		}

		// EL 16/04 hourly operating point, after polarization has largely settled.
		for (int i = 0; i < 6000; ++i)
			cab.TractionForce(stepSeconds);
		CHECK(pack.TripReason() == physics::StoragePort::Trip::none);
		CHECK(std::abs(sign * cab.Im - 96) < 2);
		CHECK(std::abs(sign * cab.Ft() - 20000) < 1000);
		CHECK(pack.StateOfCharge() < 1);
		auto const charge{pack.Section(0).chargeAh};
		auto const polarization{pack.Section(0).polarizationVoltage};
		cab.SetMainCtrlPos(0);
		cab.MainCtrlActualPos = 0;
		cab.TractionForce(stepSeconds);
		CHECK(pack.Current() == 0);
		CHECK(cab.Ft() == 0);
		CHECK(pack.Section(0).chargeAh == charge);
		CHECK(pack.Section(0).polarizationVoltage < polarization);
	}
}

TEST_CASE("ASF: motor overload and section overcurrent are independent")
{
	test::vehicle engine{test::definition::source("docs/asf_v1/asf.fiz"), 0.0, "test", 1};
	energize(engine, false);
	auto const &pack{*engine->TractionPack()};
	SUBCASE("parallel sections split the stalled series motor current")
	{
		selectNotch(engine.physics(), 3, 0);
		engine->TractionForce(stepSeconds);
		REQUIRE(engine->Im > 140);
		CHECK(pack.LastPoint().sections.at(0).current < 100);
		for (int i = 0; i < 20; ++i)
			engine->TractionForce(stepSeconds);
		CHECK(engine->FuseFlag);
		CHECK(pack.TripReason() == physics::StoragePort::Trip::none);
	}
	SUBCASE("direct start in parallel exceeds the pack limit")
	{
		selectNotch(engine.physics(), 9, 0);
		engine->TractionForce(stepSeconds);
		CHECK(pack.TripReason() == physics::StoragePort::Trip::overcurrent);
		CHECK(pack.Current() == 0);
		CHECK(pack.Section(0).chargeAh == 455);
		CHECK(engine->Ft() == 0);
	}
}
