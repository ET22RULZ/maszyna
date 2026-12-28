/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/lowvoltagecircuit.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace physics
{
namespace
{
constexpr double currentTolerance{1e-8}; // A per bus
constexpr auto busCount{static_cast<std::size_t>(LowVoltageBus::count)};
std::size_t nodeIndex(std::size_t const unit, LowVoltageBus const bus)
{
	return unit * busCount + static_cast<std::size_t>(bus);
}

bool validElement(double const emf, double const resistance)
{
	return std::isfinite(emf) && emf >= 0 && std::isfinite(resistance) && resistance > 0
	    && std::isfinite(1 / resistance) && std::isfinite(emf / resistance);
}

// Each node has a conductance to the return, a Norton current and links to the other nodes.
// Eliminate one bus at a time by replacing its star with equivalent links between its neighbours.
// This avoids subtracting nearly equal conductances on a long, lightly loaded cable.
struct Node
{
	double ground{};
	double injection{};
	std::span<double> links;
	double total{};
};

// Single-vehicle solves are the common case. Keep their work arrays on the stack.
// Larger electrically connected groups retain exactly the same nodal equations.
template <class T, std::size_t N = busCount>
struct WorkArray
{
	std::array<T, N> local{};
	std::vector<T> group;
	[[nodiscard]] std::span<T> values(std::size_t const count)
	{
		if (count <= N)
			return std::span{local}.first(count);
		group.resize(count);
		return group;
	}
};

using Network = std::span<Node>;

void eliminate(Network nodes, std::size_t const index)
{
	auto &node{nodes[index]};
	node.total = node.ground;
	for (auto i = index + 1; i < nodes.size(); ++i)
		node.total += node.links[i];
	if (node.total == 0)
		return;
	for (auto i = index + 1; i < nodes.size(); ++i)
	{
		if (node.links[i] == 0)
			continue;
		auto const share{node.links[i] / node.total};
		nodes[i].ground += share * node.ground;
		nodes[i].injection += share * node.injection;
		for (auto j = i + 1; j < nodes.size(); ++j)
			nodes[i].links[j] += share * node.links[j];
	}
}

void solveVoltages(Network nodes)
{
	for (std::size_t i = 0; i < nodes.size(); ++i)
		eliminate(nodes, i);
	for (auto i = nodes.size(); i > 0; --i)
	{
		auto &node{nodes[i - 1]};
		if (node.total == 0)
		{
			node.injection = 0; // floating island
			continue;
		}
		auto current{node.injection};
		for (auto j = i; j < nodes.size(); ++j)
			current += node.links[j] * nodes[j].injection;
		node.injection = current / node.total; // reuse the eliminated RHS for the solution
	}
}

double branchCurrent(double const from, double const to, double const resistance)
{
	// A few ulps at open circuit must not produce a fictitious current through a low resistance.
	if (std::abs(from - to) <= 8 * std::numeric_limits<double>::epsilon() * std::max(from, to))
		return 0;
	return (from - to) / resistance;
}

// A current-limited source against a near-equal current demand can reduce the
// trial voltage by the same small fraction on every pass. Extrapolate the last
// two contracting steps (Aitken delta squared) and verify KCL on the next pass.
double accelerated(double const volts, double const delta, double const previous, double const upper)
{
	if (delta * previous <= 0 || std::abs(delta) >= std::abs(previous))
		return volts;
	return std::clamp(volts + delta * delta / (previous - delta), 0.0, upper);
}
} // namespace

bool LowVoltageCircuit::Branch::Conducts(bool const batteryOn) const
{
	return Available() && (batteryOn || kind != Kind::link || (from != Bus::battery && to != Bus::battery));
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::add(Branch const branch)
{
	if (branch.from >= Bus::count || branch.to >= Bus::count || !validElement(branch.emf, branch.resistance)
	    || !std::isfinite(branch.fuseAmps) || branch.fuseAmps < 0)
		return std::nullopt;
	branches.push_back(branch);
	if (charger && branch.kind == Kind::source && branch.from == Bus::converter)
		branches.back().enabled = false;
	return branches.size() - 1;
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddSource(Bus const bus, double const emf,
                                                                      double const resistance, double const fuseAmps)
{
	return add({Kind::source, bus, bus, emf, resistance, fuseAmps});
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddLoad(Bus const bus, double const resistance, double const fuseAmps)
{
	return add({Kind::load, bus, bus, 0, resistance, fuseAmps});
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::Connect(Bus const from, Bus const to, double const resistance,
                                                                    double const fuseAmps)
{
	if (from == to)
		return std::nullopt;
	return add({Kind::link, from, to, 0, resistance, fuseAmps});
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddCurrentLoad(Bus const bus, double const amps,
                                                                             double const kneeVoltage, double const fuseAmps)
{
	if (!std::isfinite(amps) || amps <= 0 || !std::isfinite(kneeVoltage) || kneeVoltage <= 0)
		return std::nullopt;
	Branch branch{Kind::currentLoad, bus, bus, 0, kneeVoltage / amps, fuseAmps};
	branch.demand = amps;
	branch.knee = kneeVoltage;
	return add(branch);
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddPowerLoad(Bus const bus, double const watts,
                                                                         double const kneeVoltage, double const fuseAmps)
{
	if (!std::isfinite(watts) || watts <= 0 || !std::isfinite(kneeVoltage) || kneeVoltage <= 0)
		return std::nullopt;
	Branch branch{Kind::powerLoad, bus, bus, 0, kneeVoltage * kneeVoltage / watts, fuseAmps};
	branch.demand = watts;
	branch.knee = kneeVoltage;
	return add(branch);
}

double LowVoltageCircuit::Branch::Conductance(double const volts) const
{
	if (faults.shortOhms > 0)
		return 1 / faults.shortOhms;
	if (volts > knee && kind == Kind::currentLoad)
		return demand / volts;
	if (volts > knee && kind == Kind::powerLoad)
		return demand / volts / volts;
	return 1 / resistance;
}

bool LowVoltageCircuit::LimitSource(BranchId const id, double const amps)
{
	if (id >= branches.size() || branches[id].kind != Kind::source || branches[id].pack || branches[id].driven
	    || (charger && charger->state.bac && charger->state.converter == id)
	    || !std::isfinite(amps) || amps <= 0)
		return false;
	branches[id].currentLimit = amps;
	return true;
}

bool LowVoltageCircuit::SetSource(BranchId const id, double const emf, double const resistance)
{
	if (id >= branches.size() || branches[id].kind != Kind::source || branches[id].pack || branches[id].driven
	    || !validElement(emf, resistance))
		return false;
	branches[id].emf = emf;
	branches[id].resistance = resistance;
	return true;
}

bool LowVoltageCircuit::SetEnabled(BranchId const id, bool const enabled)
{
	if (id >= branches.size() || branches[id].programmed || branches[id].managed
	    || (branches[id].kind == Kind::link && branches[id].winding))
		return false;
	if (charger)
	{
		auto const &state{charger->state};
		if (state.bac == id || state.feeder == id || state.cable == id
		    || (enabled && branches[id].kind == Kind::source && branches[id].from == Bus::converter && id != state.converter))
			return false;
	}
	branches[id].enabled = enabled;
	return true;
}

bool LowVoltageCircuit::ReplaceFuse(BranchId const id)
{
	if (id >= branches.size() || !branches[id].blown)
		return false;
	branches[id].blown = false;
	branches[id].heat = 0;
	return true;
}

double LowVoltageCircuit::conductance(Branch const &branch, double const volts) const
{
	if (starter && &branch == &branches[starter->branch] && branch.faults.shortOhms == 0)
		return volts > 0 ? starter->current(volts, branch.resistance) / volts : 0;
	if (branch.kind == Kind::coil && volts > 0)
		return windings[*branch.winding].model.MeanCurrent(volts, trialSeconds) / volts;
	return branch.Conductance(volts);
}

void LowVoltageCircuit::Grid::updateVoltages()
{
	auto const size{units.size() * busCount};
	WorkArray<Node> rows;
	WorkArray<double, busCount * busCount> matrix;
	auto const nodes{rows.values(size)};
	auto const links{matrix.values(size * size)};
	for (std::size_t i = 0; i < size; ++i)
		nodes[i].links = links.subspan(i * size, size);
	for (std::size_t index = 0; index < units.size(); ++index)
	{
		auto const &net{*units[index].circuit};
		auto const batteryOn{units[index].batteryOn};
		for (auto const &branch : net.branches)
		{
			if (!branch.Conducts(batteryOn))
				continue;
			auto const from{nodeIndex(index, branch.from)};
			auto const to{nodeIndex(index, branch.to)};
			if (branch.region == Region::blocked)
				continue;
			if (branch.kind == Kind::link)
			{
				// A conducting diode has a fixed forward drop. A series regulator
				// transfers equal current between buses even when limiting.
				auto const limited{branch.region == Region::limited};
				auto const offset{limited ? -branch.currentLimit : branch.emf / branch.LinkOhms()};
				nodes[from].injection += offset;
				nodes[to].injection -= offset;
				if (!limited)
					nodes[std::min(from, to)].links[std::max(from, to)] += 1 / branch.LinkOhms();
			}
			else if (branch.region == Region::limited)
				nodes[from].injection += branch.currentLimit;
			else
			{
				nodes[from].ground += net.conductance(branch, net.Reading(branch.from).voltage);
				if (branch.faults.shortOhms == 0)
					nodes[from].injection += branch.emf / branch.resistance;
			}
		}
		for (auto const &supply : net.supplies)
		{
			if (supply.config.drive != DriveType::dcDc || supply.inputSiemens <= 0)
				continue;
			auto const bus{supply.config.input};
			nodes[nodeIndex(index, bus)].ground += supply.inputSiemens;
		}
	}
	for (auto const &cable : cables)
	{
		auto const a{nodeIndex(cable.first, cable.bus)};
		auto const b{nodeIndex(cable.second, cable.bus)};
		nodes[std::min(a, b)].links[std::max(a, b)] += 1 / cable.ohms;
	}
	solveVoltages(nodes);
	for (std::size_t i = 0; i < nodes.size(); ++i)
		units[i / busCount].circuit->readings[i % busCount] = {nodes[i].injection};
}

void LowVoltageCircuit::updateCurrents(bool const batteryOn)
{
	for (auto &branch : branches)
	{
		branch.current = 0;
		if (!branch.Conducts(batteryOn))
			continue;
		auto &from{readings[static_cast<std::size_t>(branch.from)]};
		auto &to{readings[static_cast<std::size_t>(branch.to)]};
		if (branch.faults.shortOhms > 0)
		{
			branch.current = from.voltage / branch.faults.shortOhms;
			from.loadCurrent += branch.current;
			continue;
		}
		switch (branch.kind)
		{
		case Kind::source:
			if (branch.region != Region::blocked)
				branch.current = branchCurrent(branch.emf, from.voltage, branch.resistance);
			if (branch.currentLimit > 0)
				branch.current = branch.allowReverse ? std::min(branch.current, branch.currentLimit)
				                                     : std::clamp(branch.current, 0.0, branch.currentLimit);
			from.sourceCurrent += branch.current;
			break;
		case Kind::motor:
			if (branch.region != Region::blocked)
				branch.current = std::max(0.0, branchCurrent(from.voltage, branch.emf, branch.resistance));
			from.loadCurrent += branch.current;
			break;
		case Kind::coil:
		case Kind::load:
		case Kind::currentLoad:
		case Kind::powerLoad:
			branch.current = from.voltage * conductance(branch, from.voltage);
			from.loadCurrent += branch.current;
			break;
		case Kind::link:
			if (branch.region == Region::blocked)
				break;
			branch.current = branch.region == Region::limited ? branch.currentLimit
			                  : branchCurrent(from.voltage, to.voltage + branch.emf, branch.LinkOhms());
			from.linkCurrent += branch.current;
			to.linkCurrent -= branch.current;
			break;
		}
	}
	for (auto const &supply : supplies)
	{
		if (supply.config.drive != DriveType::dcDc || supply.inputSiemens <= 0)
			continue;
		auto &bus{readings[static_cast<std::size_t>(supply.config.input)]};
		bus.loadCurrent += supply.inputSiemens * bus.voltage;
	}
}

double LowVoltageCircuit::Grid::updateCurrents()
{
	for (auto const &unit : units)
		unit.circuit->updateCurrents(unit.batteryOn);
	for (auto &cable : cables)
	{
		auto const index{static_cast<std::size_t>(cable.bus)};
		auto &first{units[cable.first].circuit->readings[index]};
		auto &second{units[cable.second].circuit->readings[index]};
		cable.current = branchCurrent(first.voltage, second.voltage, cable.ohms);
		first.linkCurrent += cable.current;
		second.linkCurrent -= cable.current;
	}
	double error{};
	for (auto const &unit : units)
		error = std::max(error, unit.circuit->residual());
	return error;
}

double LowVoltageCircuit::residual() const
{
	double error{};
	for (auto const &bus : readings)
	{
		auto const residual{bus.sourceCurrent - bus.loadCurrent - bus.linkCurrent};
		if (!std::isfinite(bus.voltage) || bus.voltage < 0 || !std::isfinite(residual))
			return std::numeric_limits<double>::infinity();
		error = std::max(error, std::abs(residual));
	}
	return error;
}

bool LowVoltageCircuit::selectLinkRegions(bool const batteryOn)
{
	if (!charger)
		return false;
	auto &feeder{branches[charger->state.feeder]};
	if (feeder.oneWay && feeder.Conducts(batteryOn))
	{
		auto const amps{branchCurrent(Reading(feeder.from).voltage, Reading(feeder.to).voltage + feeder.emf,
		                              feeder.LinkOhms())};
		auto const region{amps > 0 ? Region::linear : Region::blocked};
		if (region != feeder.region && std::abs(amps) > currentTolerance * 0.01)
		{
			feeder.region = region;
			return true;
		}
	}
	auto &cable{branches[charger->state.cable]};
	if (cable.currentLimit > 0 && cable.Conducts(batteryOn))
	{
		auto const amps{branchCurrent(Reading(cable.from).voltage, Reading(cable.to).voltage, cable.LinkOhms())};
		auto const region{amps > cable.currentLimit ? Region::limited : Region::linear};
		if (region != cable.region && std::abs(amps - cable.currentLimit) > currentTolerance * 0.01)
		{
			cable.region = region;
			return true;
		}
	}
	return false;
}

bool LowVoltageCircuit::selectMotorRegions(bool const batteryOn)
{
	// A disconnected or coasting motor cannot power an otherwise dead bus.
	if (!pump && drives.empty())
		return false;
	bool changed{};
	for (auto &motor : branches)
	{
		if (motor.kind != Kind::motor || motor.faults.shortOhms > 0 || !motor.Conducts(batteryOn))
			continue;
		auto const amps{branchCurrent(Reading(motor.from).voltage, motor.emf, motor.resistance)};
		auto const region{amps > 0 ? Region::linear : Region::blocked};
		if (region != motor.region && std::abs(amps) > currentTolerance * 0.01)
		{
			motor.region = region;
			changed = true;
		}
	}
	return changed;
}

// Remove reverse-biased converters before limiting the remaining sources. Otherwise an
// unloaded pair can be mistaken for an overload solely due to circulating current.
bool LowVoltageCircuit::selectRegions(bool const batteryOn)
{
	if (selectMotorRegions(batteryOn))
		return true;
	bool changed{};
	for (auto &branch : branches)
	{
		if (branch.kind != Kind::source || branch.currentLimit == 0 || !branch.Conducts(batteryOn))
			continue;
		auto const volts{Reading(branch.from).voltage};
		auto const amps{branchCurrent(branch.emf, volts, branch.resistance)};
		if (!branch.allowReverse && amps < 0 && branch.region != Region::blocked)
		{
			// A change between the two clamps must first test the droop line.
			// Jumping directly between zero and rated current can oscillate forever.
			branch.region = branch.region == Region::limited ? Region::linear : Region::blocked;
			changed = true;
		}
	}
	if (changed)
		return true;
	for (auto &branch : branches)
	{
		if (branch.kind != Kind::source || branch.currentLimit == 0 || !branch.Conducts(batteryOn))
			continue;
		auto const amps{branchCurrent(branch.emf, Reading(branch.from).voltage, branch.resistance)};
		if (amps <= 0 && branch.region == Region::blocked)
			continue;
		// At the exact knee the two equations are equivalent. Keep the active one
		// when reconstructing current from the voltage loses a few ulps.
		if (branch.region != Region::blocked && std::abs(amps - branch.currentLimit) < currentTolerance * 0.01)
			continue;
		auto const region{branch.region != Region::blocked && amps > branch.currentLimit ? Region::limited : Region::linear};
		if (region != branch.region)
		{
			branch.region = region;
			changed = true;
		}
	}
	return changed;
}

bool LowVoltageCircuit::Grid::settle()
{
	// Start at the upper voltage bound to find the high-voltage operating point of a power load.
	double upper{};
	struct Sample
	{
		LowVoltageReading *bus{};
		double before{};
		double previous{};
	};
	WorkArray<Sample> samples;
	auto const buses{samples.values(units.size() * busCount)};
	std::size_t next{};
	for (auto const &unit : units)
	{
		for (auto &branch : unit.circuit->branches)
		{
			if (!branch.pack)
				branch.region = (branch.oneWay || (branch.kind == Kind::motor && branch.faults.shortOhms == 0)) ? Region::blocked : Region::linear;
			if (branch.Conducts(unit.batteryOn) && branch.region != Region::blocked)
				upper = std::max(upper, branch.emf);
		}
		for (auto &bus : unit.circuit->readings)
			buses[next++].bus = &bus;
	}
	for (auto const &sample : buses)
		sample.bus->voltage = upper;

	bool extrapolate{};
	for (unsigned iteration = 0; iteration < iterationLimit; ++iteration)
	{
		// Near current saturation a constant-power load may have no upper root.
		if (iterationLimit >= 8 && iteration == iterationLimit / 2)
		{
			for (auto const &sample : buses)
				sample.bus->voltage = 0;
			extrapolate = false;
		}
		for (auto &sample : buses)
			sample.before = sample.bus->voltage;
		for (auto const &unit : units)
			++unit.circuit->balance.iterations;
		updateVoltages();
		if (std::ranges::any_of(units, [](Unit const &u) { return u.circuit->selectLinkRegions(u.batteryOn); }))
		{
			extrapolate = false;
			continue;
		}
		auto const error{updateCurrents()};
		if (!std::isfinite(error))
			return false;
		if (std::ranges::any_of(units, [](Unit const &u) { return u.circuit->selectRegions(u.batteryOn); }))
		{
			extrapolate = false;
			continue;
		}
		if (error <= currentTolerance)
		{
			for (auto const &unit : units)
				unit.circuit->balance.maxResidual = std::max(unit.circuit->balance.maxResidual, error);
			return true;
		}
		for (auto &sample : buses)
		{
			auto &volts{sample.bus->voltage};
			auto const delta{volts - sample.before};
			if (extrapolate)
				volts = accelerated(volts, delta, sample.previous, upper);
			sample.previous = delta;
		}
		extrapolate = !extrapolate;
	}
	return false;
}

} // namespace physics
