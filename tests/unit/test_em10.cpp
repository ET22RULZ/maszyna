#include "stdafx.h"
#include "doctest.h"

#include "physics/components/em10/tractioncircuit.h"

#include <numbers>

namespace
{
using Circuit = physics::em10::TractionCircuit;

Circuit::Inputs start()
{
	return {.dt = 0.01, .voltage = 3000.0, .demand = 310.0, .enabled = {true, true}};
}

void advance(Circuit &circuit, Circuit::Inputs const &in, int steps)
{
	for (int step = 0; step < steps; ++step)
	{
		circuit.Update(in);
	}
}

constexpr double radiansPerRpm{std::numbers::pi / 30.0};
} // namespace

TEST_CASE("EM10 - two current orders rise in six seconds and the wire carries the average input current")
{
	Circuit circuit;
	auto in{start()};
	advance(circuit, in, 300);
	CHECK(circuit.Branches()[0].current == doctest::Approx(155.0));
	advance(circuit, in, 300);
	for (auto const &group : circuit.Branches())
	{
		CHECK(group.current == doctest::Approx(310.0));
		CHECK(group.fieldShare == doctest::Approx(0.97));
		CHECK(group.moment[0] == doctest::Approx(group.moment[1]));
		CHECK(group.moment[0] > 8000.0);
	}
	CHECK(circuit.LineCurrent() == doctest::Approx(2.0 * 310.0 * 2.0 * 310.0 * 0.6319 / in.voltage));
	in.demand = 500.0;
	circuit.Update(in);
	CHECK(circuit.Branches()[1].current == doctest::Approx(310.0));
}

TEST_CASE("EM10 - a faster axle increases only its group's demand for voltage, then limits its current")
{
	Circuit circuit;
	auto in{start()};
	in.omega = {40.0, 40.0, 40.0, 40.0};
	advance(circuit, in, 600);
	in.omega[0] = 120.0;
	circuit.Update(in);
	auto const &first{circuit.Branches()[0]};
	auto const &second{circuit.Branches()[1]};
	CHECK(first.duty == 1.0);
	CHECK(first.current < second.current);
	CHECK(first.current > 0.0);
	CHECK(second.current == doctest::Approx(310.0));
	CHECK(second.duty < 1.0);
	in.enabled[0] = false;
	circuit.Update(in);
	CHECK(first.current == 0.0);
	CHECK(first.reference == 0.0);
	CHECK(first.moment[1] == 0.0);
	CHECK(circuit.LineCurrent() == doctest::Approx(second.LineCurrent()));
}

TEST_CASE("EM10 - full conduction reproduces LKa-493 shaft torque at 1500 V and half field")
{
	Circuit circuit;
	auto in{start()};
	in.omega.fill(655.3 * radiansPerRpm);
	advance(circuit, in, 601);
	auto const &group{circuit.Branches()[0]};
	CHECK(group.duty == doctest::Approx(1.0));
	CHECK(group.current == doctest::Approx(310.0));
	CHECK(group.moment[0] == doctest::Approx(5873.8).epsilon(0.001));
	CHECK(group.fieldShare == doctest::Approx(0.5));
	in.voltage = 2000.0;
	circuit.Update(in);
	CHECK(group.current < 200.0);
	CHECK(group.moment[0] > 0.0);
	in.voltage = 0.0;
	circuit.Update(in);
	CHECK(circuit.LineCurrent() == 0.0);
	CHECK(group.current == 0.0);
	CHECK(group.reference == 0.0);
}

TEST_CASE("EM10 - switching ranges keep their physical pulse widths")
{
	using enum Circuit::Mode;
	Circuit::Group group;
	CHECK(group.Switching().mode == off);
	group.duty = 0.06;
	CHECK(group.Switching().mode == frequency);
	CHECK(group.Switching().frequency == doctest::Approx(150.0));
	CHECK(group.Switching().onTime == doctest::Approx(0.0004));
	group.duty = 0.60;
	CHECK(group.Switching().mode == pulseWidth);
	CHECK(group.Switching().frequency == 300.0);
	CHECK(group.Switching().onTime == doctest::Approx(0.002));
	group.duty = 0.95;
	CHECK(group.Switching().mode == highDuty);
	CHECK(group.Switching().frequency == 100.0);
	CHECK(group.Switching().onTime == doctest::Approx(0.0095));
	group.duty = 1.0;
	CHECK(group.Switching().mode == continuous);
	CHECK(group.Switching().frequency == 0.0);
}

TEST_CASE("EM10 - the smoothing reactor freewheels after cutoff without returning current to the line")
{
	Circuit circuit;
	circuit.config.inductance = 0.1;
	auto in{start()};
	advance(circuit, in, 600);
	auto const &group{circuit.Branches()[0]};
	in.demand = 0.0;
	circuit.Update(in);
	CHECK(group.current == doctest::Approx(310.0 / (1.0 + 2.0 * 0.6319 * in.dt / circuit.config.inductance)));
	CHECK(circuit.LineCurrent() == 0.0);
	advance(circuit, in, 300);
	CHECK(group.current < 1e-6);
}

TEST_CASE("EM10 - static armature current follows voltage balance at intermediate field and partial load")
{
	Circuit circuit;
	circuit.config.riseTime = 0.0;
	auto in{start()};
	// Pick the motor speed that makes the 1500 V operating point fall at the given duty.
	in.voltage = 3000.0 / 0.84;
	in.omega.fill(563.4 * radiansPerRpm);
	circuit.Update(in);
	auto const &group{circuit.Branches()[0]};
	CHECK(group.duty == doctest::Approx(0.84));
	CHECK(group.fieldShare == doctest::Approx(0.75));
	CHECK(group.moment[0] == doctest::Approx(6900.9).epsilon(0.001));
	// At the continuous speed the regulator can hold a lower current.
	in.voltage = 3000.0;
	in.demand = 175.0;
	in.omega.fill(28.2 * 4.437 / (3.6 * 0.55));
	circuit.Update(in);
	CHECK(group.current == doctest::Approx(175.0));
	CHECK(group.duty < 1.0);
	CHECK(group.moment[0] > 0.0);
}

TEST_CASE("EM10 - at rest one PT closes the power balance including the backward Euler inductive term")
{
	for (auto const dt : {0.005, 0.01, 0.02})
	{
		Circuit circuit;
		circuit.config.inductance = 0.08;
		auto in{start()};
		in.dt = dt;
		in.enabled[1] = false;
		auto const &group{circuit.Branches()[0]};
		advance(circuit, in, static_cast<int>(std::lround(3.0 / dt)) - 1);
		auto const previous{group.current};
		circuit.Update(in);
		CHECK(group.current == doctest::Approx(155.0));
		auto const voltage{2 * 0.6319 * group.current + circuit.config.inductance * (group.current - previous) / dt};
		CHECK(in.voltage * circuit.LineCurrent() == doctest::Approx(group.current * voltage));
		in.dt = 0.0;
		in.demand = 0.0;
		circuit.Update(in);
		CHECK(group.current == doctest::Approx(155.0));
		in.dt = dt;
		in.demand = 310.0;
		in.enabled[1] = true;
		circuit.Update(in);
		CHECK(circuit.Branches()[1].current == doctest::Approx(dt * 310.0 / 6.0));
	}
}

TEST_CASE("EM10 - motoring stays passive over the supply and speed range")
{
	Circuit circuit;
	circuit.config.riseTime = 0.0;
	auto in{start()};
	for (auto const voltage : {2000.0, 2500.0, 3000.0, 3300.0, 3600.0})
	{
		in.voltage = voltage;
		for (auto const order : {30.0, 120.0, 180.0, 310.0})
		{
			in.demand = order;
			double previous{order};
			for (int speed = 0; speed <= 80; ++speed)
			{
				auto const omega{speed * 4.437 / (3.6 * 0.55)};
				in.omega.fill(omega);
				circuit.Update(in);
				auto const &group{circuit.Branches()[0]};
				CAPTURE(voltage);
				CAPTURE(order);
				CAPTURE(speed);
				CHECK(group.current <= previous + 1e-6);
				CHECK(group.current > 0.0);
				CHECK(group.duty > 0.0);
				CHECK(group.duty <= 1.0);
				CHECK(group.fieldShare >= 0.5);
				CHECK(group.fieldShare <= 0.97);
				CHECK(4.0 * group.moment[0] * omega <= voltage * circuit.LineCurrent() + 1e-3);
				previous = group.current;
			}
		}
	}
}

TEST_CASE("EM10 - full field bench point and unpowered restart")
{
	Circuit circuit;
	auto in{start()};
	// A bench supply above the normal line range puts 1500 V on each motor at duty 0.75.
	in.voltage = 4000.0;
	in.omega.fill(467.7 * radiansPerRpm);
	advance(circuit, in, 601);
	auto const &group{circuit.Branches()[0]};
	CHECK(group.duty == doctest::Approx(0.75));
	CHECK(group.fieldShare == doctest::Approx(0.97));
	CHECK(group.moment[0] == doctest::Approx(8087.4).epsilon(0.001));
	in.voltage = 0.0;
	circuit.Update(in);
	CHECK(group.Switching().mode == Circuit::Mode::off);
	in.voltage = 3000.0;
	circuit.Update(in);
	CHECK(group.current == doctest::Approx(310.0 / 600.0));
}

TEST_CASE("EM10 - CBL reduces only the spinning pair and resumes the NJH ramp after grip returns")
{
	Circuit circuit;
	auto in{start()};
	advance(circuit, in, 600);
	auto const &first{circuit.Branches()[0]};
	auto const &second{circuit.Branches()[1]};
	in.spin = {0.25, 0.0};
	circuit.Update(in);
	CHECK_FALSE(first.slipping);
	in.spin[0] = 0.26;
	advance(circuit, in, 10);
	CHECK(first.slipping);
	CHECK(first.reference == doctest::Approx(248.0));
	CHECK(first.current == doctest::Approx(248.0));
	CHECK(second.current == doctest::Approx(310.0));
	CHECK_FALSE(second.slipping);
	in.spin[0] = 0.2;
	advance(circuit, in, 10);
	CHECK(first.slipping);
	CHECK(first.current == doctest::Approx(186.0));
	in.spin[0] = 0.125;
	advance(circuit, in, 60);
	CHECK_FALSE(first.slipping);
	CHECK(first.current == doctest::Approx(217.0));
	in.demand = 205.0;
	circuit.Update(in);
	CHECK(first.reference == 205.0);
	CHECK(second.reference == 205.0);
}

TEST_CASE("EM10 - wheelspin reduction respects actual current, elapsed time and freewheeling")
{
	Circuit circuit;
	auto in{start()};
	in.omega.fill(180.0);
	advance(circuit, in, 600);
	auto const &first{circuit.Branches()[0]};
	auto const actual{first.current};
	REQUIRE(actual < first.reference);
	REQUIRE(actual > 6.2);
	in.spin[0] = 1.0;
	circuit.Update(in);
	CHECK(first.reference == doctest::Approx(actual - 6.2));

	for (int const steps : {10, 25, 100})
	{
		Circuit c;
		auto input{start()};
		advance(c, input, 600);
		input.dt = 0.25 / steps;
		input.spin = {1., 1.};
		advance(c, input, steps);
		for (auto const &group : c.Branches())
		{
			CHECK(group.current == doctest::Approx(155.0));
		}
	}
	Circuit reactor;
	reactor.config.inductance = 1.0;
	auto load{start()};
	advance(reactor, load, 600);
	load.spin[0] = 1.0;
	advance(reactor, load, 51);
	auto const &limited{reactor.Branches()[0]};
	CHECK(limited.reference == 0.0);
	CHECK(limited.current > 0.0);
	CHECK(limited.LineCurrent() == 0.0);
	load.enabled[0] = false;
	reactor.Update(load);
	CHECK_FALSE(limited.slipping);
}
