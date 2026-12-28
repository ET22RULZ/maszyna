#include "doctest.h"
#include "physics/components/lowvoltagecircuit.h"

#include <array>
#include <cmath>

namespace
{
using physics::Contactor;
using Circuit = physics::LowVoltageCircuit;
using Bus = physics::LowVoltageBus;
using doctest::Approx;

// Synthetic 110 V winding. Pickup and dropout are current thresholds, not supply flags.
Contactor::Config winding()
{
	Contactor::Config c;
	c.nominalVoltage = 110;
	c.resistance = 110;
	c.inductance = 2.2;
	c.pickupCurrent = 0.7;
	c.dropoutCurrent = 0.2;
	c.closingDelay = 0.05;
	c.openingDelay = 0.03;
	c.economizerResistance = 110;
	c.contactResistance = 0.001;
	return c;
}
} // namespace

TEST_CASE("contactor: winding threshold precedes mechanical closure and insertion of the economizer")
{
	Contactor relay;
	REQUIRE(relay.Initialize(winding()));
	auto const pickup{0.05 - 0.02 * std::log(0.3)};
	auto const trial{relay.Evaluate(true, 110, 0.1)};
	CHECK(trial.duration == Approx(pickup));
	CHECK(trial.changed);
	CHECK(relay.Current() == 0);
	CHECK_FALSE(relay.Closed());
	REQUIRE(relay.Update(true, 110, pickup - 0.001));
	CHECK_FALSE(relay.Closed());
	REQUIRE(relay.Update(true, 110, 0.001));
	CHECK(relay.Closed());
	CHECK(relay.Current() == Approx(1 - std::exp(-pickup / 0.02)));
	REQUIRE(relay.Update(true, 110, 0.5));
	CHECK(relay.Current() == Approx(0.5));
	CHECK(relay.Closed());
}

TEST_CASE("contactor: reduced voltage holds a picked-up armature but cannot pull it in")
{
	Contactor relay;
	REQUIRE(relay.Initialize(winding()));
	REQUIRE(relay.Update(true, 65, 0.3));
	CHECK_FALSE(relay.Closed());
	REQUIRE(relay.Update(true, 110, 0.2));
	REQUIRE(relay.Update(true, 65, 0.3));
	CHECK(relay.Closed());
	CHECK(relay.Current() == Approx(65.0 / 220));
	auto const held{relay.TakeSnapshot()};
	auto const cut{relay.Evaluate(false, 110, 0.02)};
	CHECK(cut.meanCurrent == 0);
	CHECK(cut.next.current > 0);
	REQUIRE(relay.Update(false, 110, 0.02));
	REQUIRE(relay.Update(true, 110, 0.1));
	CHECK(relay.Closed());
	REQUIRE(relay.RestoreSnapshot(held));
	REQUIRE(relay.Update(false, 110, 0.05));
	CHECK_FALSE(relay.Closed());
}

TEST_CASE("contactor: invalid winding data do not replace a working model")
{
	Contactor relay;
	REQUIRE(relay.Initialize(winding()));
	auto config{winding()};
	config.pickupCurrent = config.dropoutCurrent;
	CHECK_FALSE(relay.Initialize(config));
	config = winding();
	config.inductance = 0;
	CHECK_FALSE(relay.Initialize(config));
	config = winding();
	config.openingDelay = -1;
	CHECK_FALSE(relay.Initialize(config));
	CHECK_FALSE(relay.RestoreSnapshot({-1, 0, true}));
	CHECK_FALSE(relay.Update(true, 110, -1));
	CHECK(relay.Definition().inductance == 2.2);
}

TEST_CASE("contactor: simultaneous commands retain holding current and individual pickup times")
{
	Circuit net;
	auto const supply{net.AddSource(Bus::control, 110, 0.1).value()};
	auto const hold{net.AddContactor(Bus::control, winding()).value()};
	auto const fast{net.AddContactor(Bus::control, winding()).value()};
	auto slowConfig{winding()};
	slowConfig.closingDelay = 0.1;
	auto const slow{net.AddContactor(Bus::control, slowConfig).value()};
	REQUIRE(net.SetProgram({{{{}, {}}, {{1, 0}, {hold}}, {{2, 0}, {hold, fast, slow}}}, {}}));
	REQUIRE(net.RequestPosition({1, 0}));
	REQUIRE(net.Update(true, 0.3));
	REQUIRE(net.ContactorAt(hold).Closed());
	REQUIRE(net.RequestPosition({2, 0}));
	REQUIRE(net.Update(true, 0.06));
	CHECK(net.Current(supply) > 2.3);
	CHECK(net.ContactorAt(hold).Current() == Approx(0.5).epsilon(0.005));
	CHECK(net.ContactorAt(fast).Current() == net.ContactorAt(slow).Current());
	REQUIRE(net.Update(true, 0.04));
	CHECK(net.ContactorAt(fast).Closed());
	CHECK_FALSE(net.ContactorAt(slow).Closed());
	REQUIRE(net.Update(true, 0.15));
	CHECK(net.ContactorAt(slow).Closed());
	CHECK(net.Current(supply) == Approx(1.5).epsilon(0.005));
	CHECK(net.LastBalance().sourceJ == Approx(net.LastBalance().loadJ));
	CHECK(net.LastBalance().maxResidual <= 1e-8);
}

TEST_CASE("contactor: weak supply causes repeated mechanical dropout and pickup")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 110, 5));
	auto const coil{net.AddContactor(Bus::control, winding()).value()};
	auto const power{net.AddContact(coil, Bus::control, Bus::converter, 0.009).value()};
	auto const lamp{net.AddContact(coil, Bus::control, Bus::battery, 0.009, true).value()};
	REQUIRE(net.AddLoad(Bus::converter, 0.5));
	REQUIRE(net.AddLoad(Bus::battery, 1000));
	REQUIRE(net.SetEnabled(coil, true));
	int changes{};
	for (int i = 0; i < 50; ++i)
	{
		auto const before{net.ContactorAt(coil).Closed()};
		REQUIRE(net.Update(true, 0.01));
		if (before != net.ContactorAt(coil).Closed())
			++changes;
		CHECK((net.Current(power) > 0) != (net.Current(lamp) > 0));
		CHECK(net.LastBalance().sourceJ == Approx(net.LastBalance().wireJ + net.LastBalance().loadJ));
	}
	CHECK(changes >= 6);
}

TEST_CASE("contactor: failed steps roll back motion and a blown fuse breaks the feed")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 110, 0.1));
	auto const coil{net.AddContactor(Bus::control, winding(), 0.8).value()};
	REQUIRE(net.SetEnabled(coil, true));
	std::array<Circuit::SwitchEvent, 2> const invalid{{{0.1, coil, false}, {0.09, coil, true}}};
	CHECK_FALSE(net.Update(true, 0.2, invalid));
	CHECK_FALSE(net.FuseBlown(coil));
	CHECK(net.ContactorAt(coil).Current() == 0);
	REQUIRE(net.Update(true, 0.2));
	CHECK(net.FuseBlown(coil));
	CHECK(net.Commanded(coil));
	CHECK_FALSE(net.ContactorAt(coil).Closed());
	CHECK(net.Current(coil) == 0);
}

TEST_CASE("contactor: interlocked transition waits for release, then both pickups and a camshaft deadline")
{
	Circuit net;
	auto const supply{net.AddSource(Bus::control, 110, 0.1).value()};
	auto const old{net.AddContactor(Bus::control, winding()).value()};
	auto const first{net.AddContactor(Bus::control, winding()).value()};
	auto const second{net.AddContactor(Bus::control, winding()).value()};
	auto const independent{net.AddContactor(Bus::control, winding()).value()};
	REQUIRE(net.SetEnabled(independent, true));
	Circuit::Program table;
	table.rows = {{{}, {}}, {{7, 0}, {old}}, {{8, 0}, {first, second}}, {{9, 0}, {second}}};
	table.transitions = {{{7, 0}, {8, 0}, {{{}, {}, {old}}, {{first, second}, {first, second}, {}, 0.8}}}};
	REQUIRE(net.SetProgram(table));
	REQUIRE(net.RequestPosition({7, 0}));
	REQUIRE(net.Update(true, 0.2));
	REQUIRE(net.ContactorAt(old).Closed());
	REQUIRE(net.RequestPosition({8, 0}, 0.2));
	REQUIRE(net.Update(true, 0.02));
	CHECK_FALSE(net.Commanded(old));
	CHECK(net.ContactorAt(old).Closed());
	CHECK_FALSE(net.Commanded(first));
	auto fast{net};
	REQUIRE(fast.RequestPosition({9, 0}, 0.1));
	REQUIRE(fast.Update(true, 0.005));
	CHECK(fast.ObservedPosition().main == 9);
	CHECK_FALSE(fast.Commanded(second));
	REQUIRE(fast.Update(true, 0.02));
	CHECK(fast.AppliedPosition().main == 9);
	CHECK_FALSE(fast.Commanded(first));
	CHECK(fast.Commanded(second));
	CHECK_FALSE(fast.Synchronized());
	REQUIRE(fast.Update(true, 0.1));
	CHECK(fast.Synchronized());
	REQUIRE(net.Update(true, 0.03));
	CHECK_FALSE(net.ContactorAt(old).Closed());
	CHECK(net.Commanded(first));
	CHECK(net.Commanded(second));
	CHECK_FALSE(net.ContactorAt(first).Closed());
	auto zero{net};
	REQUIRE(zero.RequestPosition({0, 3}));
	REQUIRE(zero.Update(true, 0.1));
	CHECK_FALSE(zero.InTransition());
	CHECK_FALSE(zero.Commanded(first));
	CHECK_FALSE(zero.Commanded(second));
	CHECK(zero.Commanded(independent));

	auto blocked{net};
	REQUIRE(blocked.SetSource(supply, 65, 0.1));
	REQUIRE(blocked.Update(true, 0.5));
	CHECK(blocked.InTransition());
	CHECK(blocked.Commanded(first));
	CHECK_FALSE(blocked.ContactorAt(first).Closed());
	REQUIRE(blocked.RequestPosition({9, 0}, 0.2));
	REQUIRE(blocked.Update(true, 0.3));
	CHECK(blocked.ObservedPosition().main == 9);
	CHECK_FALSE(blocked.Synchronized());
	REQUIRE(blocked.SetSource(supply, 110, 0.1));
	REQUIRE(blocked.Update(true, 0.2));
	CHECK_FALSE(blocked.InTransition());
	CHECK(blocked.AppliedPosition().main == 9);
	CHECK(blocked.Synchronized());

	REQUIRE(net.RequestPosition({8, 0}, 0.2));
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.ContactorAt(first).Closed());
	CHECK(net.InTransition());
	REQUIRE(net.Update(true, 0.02));
	CHECK_FALSE(net.InTransition());
	CHECK(net.AppliedPosition().main == 8);
	REQUIRE(net.RequestPosition({9, 0}, 0.2));
	REQUIRE(net.Update(true, 0.001));
	CHECK(net.AppliedPosition().main == 9);
	CHECK_FALSE(net.Commanded(first));
	CHECK(net.ContactorAt(first).Closed());
	CHECK(net.Commanded(second));
	CHECK(net.ContactorAt(second).Closed());
	CHECK(net.ContactorAt(independent).Closed());
}

TEST_CASE("contactor: invalid tables and competing writers cannot silently alter commands")
{
	Circuit net;
	auto const source{net.AddSource(Bus::control, 110, 0.1).value()};
	auto const coil{net.AddContactor(Bus::control, winding()).value()};
	CHECK_FALSE(net.AddContact(source, Bus::battery, Bus::control, 0.1));
	CHECK_FALSE(net.SetProgram({{{{}, {}}, {{1, 0}, {source}}}, {}}));
	CHECK_FALSE(net.SetProgram({{{{}, {}}, {{1, 0}, {coil}}, {{1, 0}, {}}}, {}}));
	Circuit::Program table;
	table.rows = {{{}, {}}, {{1, 0}, {coil}}};
	table.transitions = {{{}, {1, 0}, {{{coil}, {coil}, {coil}}}}};
	CHECK_FALSE(net.SetProgram(table));
	table.transitions = {{{}, {1, 0}, {{{coil}, {}, {}, 1.1}}}};
	CHECK_FALSE(net.SetProgram(table));
	table.transitions = {{{}, {1, 0}, {{{coil}, {}, {}, 0.7}, {{}, {}, {}, 0.3}}}};
	CHECK_FALSE(net.SetProgram(table));
	table.transitions.clear();
	REQUIRE(net.SetProgram(table));
	REQUIRE(net.RequestPosition({1, 0}));
	REQUIRE(net.Update(true, 0.1));
	CHECK_FALSE(net.SetEnabled(coil, false));
	CHECK_FALSE(net.RequestPosition({2, 0}));
	CHECK_FALSE(net.PositionKnown());
	CHECK_FALSE(net.Commanded(coil));
	CHECK(net.ContactorAt(coil).Closed());
	REQUIRE(net.Update(true, 0.1));
	CHECK_FALSE(net.ContactorAt(coil).Closed());
}

TEST_CASE("contactor: reverse sequence uses its own interlock and splits a timed phase inside one frame")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 110, 0.1));
	auto const a{net.AddContactor(Bus::control, winding()).value()};
	auto const b{net.AddContactor(Bus::control, winding()).value()};
	Circuit::Program table;
	table.rows = {{{}, {}}, {{1, 0}, {a}}, {{2, 0}, {b}}};
	table.transitions = {{{2, 0}, {1, 0}, {{{}, {}, {b}, 0.45}}}};
	REQUIRE(net.SetProgram(table));
	REQUIRE(net.RequestPosition({1, 0}));
	REQUIRE(net.Update(true, 0.2));
	REQUIRE(net.RequestPosition({2, 0}));
	REQUIRE(net.Update(true, 0.01));
	CHECK(net.Commanded(b));
	CHECK(net.ContactorAt(a).Closed());
	REQUIRE(net.Update(true, 0.2));
	REQUIRE(net.RequestPosition({1, 0}, 0.1));
	auto split{net};
	REQUIRE(net.Update(true, 0.05));
	REQUIRE(split.Update(true, 0.04));
	CHECK_FALSE(split.Commanded(a));
	CHECK_FALSE(split.ContactorAt(b).Closed());
	REQUIRE(split.Update(true, 0.01));
	CHECK(net.ContactorAt(a).Current() == Approx(split.ContactorAt(a).Current()));
	CHECK(net.ContactorAt(a).Current() == Approx(1 - std::exp(-0.005 / 0.02)).epsilon(0.001));
}

TEST_CASE("contactor: starting contacts share one deadline including winding rise and decay")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 110, 0.1));
	REQUIRE(net.AddSource(Bus::converter, 65, 0.1));
	auto config{winding()};
	config.startingContactor = true;
	auto const a{net.AddContactor(Bus::control, config).value()};
	auto const b{net.AddContactor(Bus::control, config).value()};
	auto const c{net.AddContactor(Bus::control, config).value()};
	auto const weak{net.AddContactor(Bus::converter, config).value()};
	auto const relay{net.AddContactor(Bus::control, winding()).value()};
	Circuit::Program table;
	table.rows = {{{}, {}}, {{1, 0}, {a}}, {{2, 0}, {b, c, weak, relay}}};
	REQUIRE(net.SetProgram(table));
	REQUIRE(net.RequestPosition({1, 0}, 0.1));
	REQUIRE(net.Update(true, 0.2));
	REQUIRE(net.ContactorAt(a).Closed());
	REQUIRE(net.RequestPosition({2, 0}, 0.1));
	REQUIRE(net.Update(true, 0.099));
	CHECK(net.ContactorAt(a).Closed());
	CHECK(net.ContactorAt(a).Current() < config.dropoutCurrent);
	CHECK(net.ContactorAt(b).Current() > config.pickupCurrent);
	CHECK_FALSE(net.ContactorAt(b).Closed());
	CHECK_FALSE(net.ContactorAt(c).Closed());
	CHECK(net.ContactorAt(relay).Closed());
	REQUIRE(net.Update(true, 0.001));
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK(net.ContactorAt(b).Closed());
	CHECK(net.ContactorAt(c).Closed());
	CHECK_FALSE(net.ContactorAt(weak).Closed());
	CHECK_FALSE(net.Synchronized());
	REQUIRE(net.RequestPosition({1, 0}, 0.05));
	REQUIRE(net.Update(true, 0.049));
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK(net.ContactorAt(b).Closed());
	REQUIRE(net.Update(true, 0.001));
	CHECK(net.Synchronized());
}

TEST_CASE("contactor: a late phase uses the remaining SCDelay and preserves held coils")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 110, 0.1));
	auto config{winding()};
	config.startingContactor = true;
	auto const a{net.AddContactor(Bus::control, config).value()};
	auto const b{net.AddContactor(Bus::control, config).value()};
	auto const keep{net.AddContactor(Bus::control, config).value()};
	Circuit::Program table;
	table.rows = {{{}, {}}, {{1, 0}, {keep, a}}, {{2, 0}, {keep, b}}};
	table.transitions = {{{1, 0}, {2, 0}, {{{keep}, {}, {a}, 0.4}}}};
	REQUIRE(net.SetProgram(table));
	REQUIRE(net.RequestPosition({1, 0}, 0.1));
	REQUIRE(net.Update(true, 0.2));
	REQUIRE(net.RequestPosition({2, 0}, 0.1));
	REQUIRE(net.Update(true, 0.039));
	CHECK(net.ContactorAt(a).Closed());
	CHECK_FALSE(net.Commanded(b));
	REQUIRE(net.Update(true, 0.001));
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK(net.Commanded(b));
	REQUIRE(net.Update(true, 0.059));
	CHECK_FALSE(net.ContactorAt(b).Closed());
	CHECK(net.ContactorAt(keep).Current() == Approx(0.5).epsilon(0.005));
	REQUIRE(net.Update(true, 0.001));
	CHECK(net.Synchronized());
}

TEST_CASE("contactor: current and interlocks can delay a starting contact past the step")
{
	Circuit net;
	auto const supply{net.AddSource(Bus::control, 65, 0.1).value()};
	auto config{winding()};
	config.startingContactor = true;
	auto const a{net.AddContactor(Bus::control, config).value()};
	auto const b{net.AddContactor(Bus::control, config).value()};
	Circuit::Program table;
	table.rows = {{{}, {}}, {{1, 0}, {a, b}}};
	table.transitions = {{{}, {1, 0}, {{{a}, {a}, {}, 0.5}}}};
	REQUIRE(net.SetProgram(table));
	REQUIRE(net.RequestPosition({1, 0}, 0.1));
	REQUIRE(net.Update(true, 0.15));
	CHECK_FALSE(net.ContactorAt(a).Closed());
	CHECK_FALSE(net.Commanded(b));
	CHECK(net.InTransition());
	REQUIRE(net.SetSource(supply, 110, 0.1));
	REQUIRE(net.Update(true, 0.07));
	CHECK(net.ContactorAt(a).Closed());
	CHECK(net.Commanded(b));
	CHECK_FALSE(net.ContactorAt(b).Closed());
	REQUIRE(net.Update(true, 0.1));
	CHECK(net.Synchronized());
}

TEST_CASE("LV faults: a broken winding releases, a welded armature holds its poles without coil current")
{
	Circuit net;
	REQUIRE(net.AddSource(Bus::control, 110, 0.1));
	auto config{winding()};
	config.startingContactor = true;
	auto const coil{net.AddContactor(Bus::control, config).value()};
	auto const pole{net.AddContact(coil, Bus::control, Bus::converter, 0.1).value()};
	REQUIRE(net.AddLoad(Bus::converter, 20));
	REQUIRE(net.SetProgram({{{{}, {}}, {{1, 0}, {coil}}}, {}}));
	CHECK_FALSE(net.SetFaults(coil, {.welded = true}));
	REQUIRE(net.RequestPosition({1, 0}, 0.1));
	REQUIRE(net.Update(true, 0.2));
	REQUIRE(net.ContactorAt(coil).Closed());
	REQUIRE(net.Current(pole) > 5);
	SUBCASE("open circuit")
	{
		REQUIRE(net.SetFaults(coil, {.open = true}));
		REQUIRE(net.Update(true, 0.005));
		CHECK(net.Commanded(coil));
		CHECK(net.Current(coil) == 0);
		CHECK(net.ContactorAt(coil).Closed());
		REQUIRE(net.Update(true, 0.2));
		CHECK_FALSE(net.ContactorAt(coil).Closed());
		CHECK(net.Current(pole) == 0);
		CHECK_FALSE(net.Synchronized());
		REQUIRE(net.SetFaults(coil, {}));
		REQUIRE(net.Update(true, 0.2));
		CHECK(net.Synchronized());
	}
	SUBCASE("welded")
	{
		REQUIRE(net.SetFaults(coil, {.welded = true}));
		REQUIRE(net.RequestPosition({}, 0.15));
		REQUIRE(net.Update(true, 1));
		CHECK_FALSE(net.Commanded(coil));
		CHECK(net.ContactorAt(coil).Current() < 1e-10);
		CHECK(net.ContactorAt(coil).Closed());
		CHECK(net.Current(pole) > 5);
		CHECK_FALSE(net.Synchronized());
		REQUIRE(net.SetFaults(coil, {}));
		REQUIRE(net.Update(true, 0.2));
		CHECK(net.Current(pole) == 0);
		CHECK(net.Synchronized());
	}
}
