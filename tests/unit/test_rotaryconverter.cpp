#include "doctest.h"
#include "physics/components/lowvoltagecircuit.h"

#include <array>
#include <limits>
#include <numbers>

namespace
{
using Circuit = physics::LowVoltageCircuit;
using Bus = physics::LowVoltageBus;
using Converter = physics::RotaryConverter;
using doctest::Approx;

// Synthetic 3 kV / 110 V test set. No vehicle calibration is implied.
Converter::Config machine()
{
	return {1.2, 0.03, 18, 60, 0.95, 0.09, 110, 80, 0.25, 3};
}

void checkEnergy(Circuit const &net)
{
	auto const &balance{net.LastBalance()};
	auto const &e{balance.rotary};
	auto const losses{e.motorCopperJ + e.generatorCopperJ + e.dragJ + e.limiterJ};
	CHECK(e.inputJ == Approx(e.outputJ + e.kineticChangeJ + losses).epsilon(1e-8).scale(1));
	CHECK(balance.sourceJ + balance.batteryJ == Approx(balance.loadJ + balance.wireJ).epsilon(1e-8).scale(1));
	CHECK(balance.maxResidual <= 1e-8);
}
} // namespace

TEST_CASE("rotary converter: acceleration, load torque, regulation and rundown conserve energy")
{
	Circuit net;
	auto const id{net.AddRotaryConverter(machine()).value()};
	auto const load{net.AddLoad(Bus::converter, 2.2).value()};
	REQUIRE(net.SetEnabled(load, false));
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 0.01));
	auto const *shaft{net.Rotary()};
	CHECK(shaft->Speed() > 0);
	CHECK(shaft->Field() > 0);
	CHECK(net.Reading(Bus::converter).voltage < 10);
	auto const startingCurrent{net.LastBalance().rotary.inputJ / 30};
	CHECK(startingCurrent > 45);
	checkEnergy(net);
	REQUIRE(net.Update(true, 3));
	auto const freeSpeed{shaft->Speed()};
	auto const noLoadField{shaft->Field()};
	CHECK(freeSpeed == Approx(3000 * 18 / (18 * 18 + 60 * 0.03)));
	CHECK(net.Reading(Bus::converter).voltage == Approx(110).epsilon(0.001));
	CHECK(net.Current(id) == Approx(0));
	checkEnergy(net);
	REQUIRE(net.SetEnabled(load, true));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Reading(Bus::converter).voltage < 108);
	CHECK(shaft->Speed() < freeSpeed);
	checkEnergy(net);
	REQUIRE(net.Update(true, 3));
	CHECK(net.Reading(Bus::converter).voltage == Approx(110).epsilon(0.001));
	CHECK(shaft->Field() > noLoadField);
	CHECK(net.Current(id) == Approx(50).epsilon(0.001));
	CHECK(net.LastBalance().rotary.outputJ == Approx(net.LastBalance().loadJ));
	checkEnergy(net);
	auto const stored{shaft->KineticEnergy()};
	REQUIRE(net.SetRotarySupply(0));
	REQUIRE(net.Update(true, 0.5));
	CHECK(shaft->KineticEnergy() < stored);
	CHECK(net.LastBalance().rotary.inputJ == 0);
	CHECK(net.LastBalance().rotary.outputJ > 0);
	CHECK(net.Reading(Bus::converter).voltage < 100);
	checkEnergy(net);
	REQUIRE(net.Update(true, 20));
	CHECK(net.Reading(Bus::converter).voltage < 1);
	checkEnergy(net);
	REQUIRE(net.Update(true, 60));
	CHECK(net.Reading(Bus::converter).voltage == 0);
	checkEnergy(net);
}

TEST_CASE("rotary converter: limiting, isolated output, fuse and weak high-voltage supply")
{
	Circuit net;
	auto const id{net.AddRotaryConverter(machine()).value()};
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 3));
	auto const load{net.AddLoad(Bus::converter, 0.8).value()};
	REQUIRE(net.Update(true, 1));
	CHECK(net.Current(id) == Approx(80));
	CHECK(net.Reading(Bus::converter).voltage == Approx(64));
	CHECK(net.LastBalance().rotary.limiterJ > 0);
	checkEnergy(net);
	REQUIRE(net.SetEnabled(id, false));
	REQUIRE(net.Update(true, 0.25));
	CHECK(net.Current(id) == 0);
	CHECK(net.Reading(Bus::converter).voltage == 0);
	CHECK(net.Rotary()->Emf() > 0);
	checkEnergy(net);
	REQUIRE(net.SetEnabled(load, false));
	REQUIRE(net.SetEnabled(id, true));
	REQUIRE(net.SetRotarySupply(1200));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.LastBalance().rotary.inputJ == 0);
	checkEnergy(net);
	REQUIRE(net.Update(true, 50));
	CHECK(net.Rotary()->Speed() < 70);
	CHECK(net.Reading(Bus::converter).voltage < 70);
	checkEnergy(net);

	Circuit fused;
	auto const protectedId{fused.AddRotaryConverter(machine(), 20).value()};
	REQUIRE(fused.SetRotarySupply(3000));
	REQUIRE(fused.AddLoad(Bus::converter, 2));
	REQUIRE(fused.Update(true, 1));
	CHECK(fused.FuseBlown(protectedId));
	CHECK(fused.Current(protectedId) == 0);
	CHECK(fused.Rotary()->Speed() > 0);
	checkEnergy(fused);
}

TEST_CASE("rotary converter: reverse current during rundown requires a reversible winding and a closed link")
{
	for (bool const reversible : {false, true})
	{
		CAPTURE(reversible);
		Circuit net;
		auto config{machine()};
		config.allowReverse = reversible;
		auto const id{net.AddRotaryConverter(config).value()};
		REQUIRE(net.AddSource(Bus::battery, 100, 0.1));
		auto const link{net.Connect(Bus::battery, Bus::converter, 0.2).value()};
		REQUIRE(net.SetEnabled(link, false));
		REQUIRE(net.SetRotarySupply(3000));
		REQUIRE(net.Update(true, 3));
		REQUIRE(net.SetEnabled(link, true));
		REQUIRE(net.Update(true, 1));
		CHECK(net.Current(id) > 0);
		REQUIRE(net.SetRotarySupply(0));
		REQUIRE(net.Update(true, 0.6));
		CHECK((net.Current(id) < -1) == reversible);
		CHECK(net.LastBalance().rotary.inputJ == 0);
		checkEnergy(net);
		REQUIRE(net.SetEnabled(link, false));
		REQUIRE(net.Update(true, 0.1));
		CHECK(net.Current(id) == 0);
		checkEnergy(net);
	}
}

TEST_CASE("rotary converter: invalid data and failed solves leave the shaft, field and balance unchanged")
{
	Circuit net;
	CHECK_FALSE(net.SetRotarySupply(3000));
	auto invalid{machine()};
	invalid.inertia = 0;
	CHECK_FALSE(net.AddRotaryConverter(invalid));
	invalid = machine();
	invalid.fieldTime = std::numeric_limits<double>::quiet_NaN();
	CHECK_FALSE(net.AddRotaryConverter(invalid));
	auto const id{net.AddRotaryConverter(machine()).value()};
	CHECK(net.RotaryAt(id) == net.Rotary());
	CHECK_FALSE(net.LimitSource(id, 20));
	CHECK_FALSE(net.SetSource(id, 110, 0.1));
	CHECK_FALSE(net.SetRotarySupply(-1));
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 0.4));
	auto const saved{net.Rotary()->TakeSnapshot()};
	auto const energy{net.LastBalance().rotary.inputJ};
	std::array<Circuit::SwitchEvent, 2> const invalidEvents{{{0.1, id, false}, {0.09, id, true}}};
	CHECK_FALSE(net.Update(true, 0.2, invalidEvents));
	CHECK(net.LastBalance().rotary.inputJ == energy);
	CHECK(net.Commanded(id));
	CHECK_FALSE(net.RestoreRotary({-1, 0}));
	CHECK_FALSE(net.RestoreRotary({0, 1.01}));
	REQUIRE(net.Update(true, 0));
	CHECK(net.LastBalance().rotary.inputJ == 0);
	CHECK(net.Rotary()->Speed() == saved.speed);
	CHECK(net.Rotary()->Field() == saved.field);
	REQUIRE(net.SetRotarySupply(0));
	auto replay{net};
	REQUIRE(net.Update(true, 0.5));
	REQUIRE(replay.Update(true, 0.1));
	REQUIRE(replay.RestoreRotary(saved));
	for (int i = 0; i < 50; ++i)
		REQUIRE(replay.Update(true, 0.01));
	CHECK(replay.Rotary()->Speed() == Approx(net.Rotary()->Speed()).epsilon(1e-10));
	CHECK(replay.Rotary()->Field() == Approx(net.Rotary()->Field()).epsilon(1e-10));
}

TEST_CASE("LV meters: calibrated field and motor input current use the solved machine operating point")
{
	Circuit net;
	auto config{machine()};
	config.fullFieldAmps = -1;
	CHECK_FALSE(net.AddRotaryConverter(config));
	config.fullFieldAmps = 3;
	REQUIRE(net.AddRotaryConverter(config));
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 0.01));
	auto const meters{net.ReadMeters(true)};
	CHECK(meters.inputCurrent == Approx(net.LastBalance().rotary.inputJ / 30));
	CHECK(meters.fieldCalibrated);
	CHECK(meters.fieldCurrent == Approx(net.Rotary()->Field() * 3));
	CHECK(meters.fieldPercent == Approx(net.Rotary()->Field() * 100));
	CHECK(meters.rpm == Approx(net.Rotary()->Speed() * 30 / std::numbers::pi));
	REQUIRE(net.SetRotarySupply(0));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.ReadMeters(true).inputCurrent == 0);
	CHECK(net.ReadMeters(true).rpm > 0);
}

TEST_CASE("LV faults: regulator failure, field loss, generator isolation and recovery")
{
	using enum Converter::ExcitationFault;
	Circuit net;
	CHECK_FALSE(net.SetExcitationFault(fieldLoss));
	auto const generator{net.AddRotaryConverter(machine()).value()};
	REQUIRE(net.AddLoad(Bus::converter, 11));
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 4));
	REQUIRE(net.ReadMeters(true).converterVoltage == Approx(110).epsilon(0.001));
	SUBCASE("regulator driven to either stop")
	{
		REQUIRE(net.SetExcitationFault(regulatorHigh));
		REQUIRE(net.Update(true, 1));
		CHECK(net.ReadMeters(true).converterVoltage > 120);
		CHECK(net.ReadMeters(true).fault);
		checkEnergy(net);
		REQUIRE(net.SetExcitationFault(regulatorLow));
		REQUIRE(net.Update(true, 1));
		CHECK(net.ReadMeters(true).converterVoltage == 0);
		CHECK(net.ReadMeters(true).rpm > 0);
		REQUIRE(net.SetExcitationFault(none));
	}
	SUBCASE("loss of excitation with drive still powered")
	{
		REQUIRE(net.SetExcitationFault(fieldLoss));
		REQUIRE(net.Update(true, 3));
		CHECK(net.ReadMeters(true).converterVoltage < 50);
		CHECK(net.ReadMeters(true).inputCurrent > 0);
		checkEnergy(net);
		REQUIRE(net.SetExcitationFault(none));
	}
	SUBCASE("machine outage")
	{
		REQUIRE(net.SetFaults(generator, {.open = true}));
		REQUIRE(net.Update(true, 0.2));
		CHECK(net.Current(generator) == 0);
		CHECK(net.ReadMeters(true).inputCurrent == 0);
		CHECK(net.ReadMeters(true).rpm > 0);
		CHECK(net.ReadMeters(true).fault);
		checkEnergy(net);
		REQUIRE(net.SetFaults(generator, {}));
	}
	REQUIRE(net.Update(true, 4));
	CHECK(net.ReadMeters(true).converterVoltage == Approx(110).epsilon(0.001));
	CHECK_FALSE(net.ReadMeters(true).fault);
}

TEST_CASE("LV fleet: parallel motor generators share load but have independent shafts, field faults and feeds")
{
	Circuit net;
	auto const first{net.AddRotaryConverter(machine()).value()};
	auto const second{net.AddRotaryConverter(machine()).value()};
	REQUIRE(net.AddLoad(Bus::converter, 1.1));
	REQUIRE(net.SetRotarySupply(3000));
	REQUIRE(net.Update(true, 4));
	CHECK(net.Current(first) == Approx(50).epsilon(0.002));
	CHECK(net.Current(second) == Approx(net.Current(first)));
	checkEnergy(net);
	REQUIRE(net.SetExcitationFault(second, Converter::ExcitationFault::fieldLoss));
	REQUIRE(net.SetRotarySupply(second, 0));
	REQUIRE(net.Update(true, 2));
	CHECK(net.ReadMeters(true).fault);
	CHECK(net.Current(first) == Approx(80));
	CHECK(net.Current(second) == 0);
	CHECK(net.RotaryAt(second)->Speed() < net.RotaryAt(first)->Speed());
	CHECK(net.RotaryAt(first)->Excitation() == Converter::ExcitationFault::none);
	checkEnergy(net);
}
