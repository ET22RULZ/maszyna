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
constexpr auto busCount{static_cast<std::size_t>(LowVoltageBus::count)};
using Voltages = std::array<double, busCount>;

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
	std::array<double, busCount> links{};
	double total{};
};

using Network = std::array<Node, busCount>;

void eliminate(Network &nodes, std::size_t const index)
{
	auto &node{nodes[index]};
	node.total = node.ground;
	for (auto i = index + 1; i < busCount; ++i)
		node.total += node.links[i];
	if (node.total == 0)
		return;
	for (auto i = index + 1; i < busCount; ++i)
	{
		auto const share{node.links[i] / node.total};
		nodes[i].ground += share * node.ground;
		nodes[i].injection += share * node.injection;
		for (auto j = i + 1; j < busCount; ++j)
			nodes[i].links[j] += share * node.links[j];
	}
}

Voltages voltages(Network &nodes)
{
	for (std::size_t i = 0; i < busCount; ++i)
		eliminate(nodes, i);
	Voltages result{};
	for (auto i = busCount; i > 0; --i)
	{
		auto const &node{nodes[i - 1]};
		if (node.total == 0)
			continue; // floating island with no source
		auto current{node.injection};
		for (auto j = i; j < busCount; ++j)
			current += node.links[j] * result[j];
		result[i - 1] = current / node.total;
	}
	return result;
}

double branchCurrent(double const from, double const to, double const resistance)
{
	// A few ulps at open circuit must not produce a fictitious current through a low resistance.
	if (std::abs(from - to) <= 8 * std::numeric_limits<double>::epsilon() * std::max(from, to))
		return 0;
	return (from - to) / resistance;
}
} // namespace

bool LowVoltageCircuit::Branch::Conducts(bool const batteryOn) const
{
	return enabled && !blown && (batteryOn || kind != Kind::link || (from != Bus::battery && to != Bus::battery));
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::add(Branch const branch)
{
	if (branch.from >= Bus::count || branch.to >= Bus::count || !validElement(branch.emf, branch.resistance)
	    || !std::isfinite(branch.fuseAmps) || branch.fuseAmps < 0)
		return std::nullopt;
	branches.push_back(branch);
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

bool LowVoltageCircuit::SetSource(BranchId const id, double const emf, double const resistance)
{
	if (id >= branches.size() || branches[id].kind != Kind::source || !validElement(emf, resistance))
		return false;
	branches[id].emf = emf;
	branches[id].resistance = resistance;
	return true;
}

bool LowVoltageCircuit::SetEnabled(BranchId const id, bool const enabled)
{
	if (id >= branches.size())
		return false;
	branches[id].enabled = enabled;
	return true;
}

bool LowVoltageCircuit::ReplaceFuse(BranchId const id)
{
	if (id >= branches.size() || !branches[id].blown)
		return false;
	branches[id].blown = false;
	return true;
}

void LowVoltageCircuit::updateVoltages(bool const batteryOn)
{
	Network nodes{};
	for (auto const &branch : branches)
	{
		if (!branch.Conducts(batteryOn))
			continue;
		auto const from{static_cast<std::size_t>(branch.from)};
		auto const to{static_cast<std::size_t>(branch.to)};
		if (branch.kind == Kind::link)
			nodes[std::min(from, to)].links[std::max(from, to)] += 1 / branch.resistance;
		else
		{
			nodes[from].ground += 1 / branch.resistance;
			nodes[from].injection += branch.emf / branch.resistance;
		}
	}
	auto const result{voltages(nodes)};
	for (std::size_t i = 0; i < busCount; ++i)
		readings[i] = {result[i]};
}

bool LowVoltageCircuit::updateCurrents(bool const batteryOn)
{
	bool opened{};
	for (auto &branch : branches)
	{
		branch.current = 0;
		if (!branch.Conducts(batteryOn))
			continue;
		auto &from{readings[static_cast<std::size_t>(branch.from)]};
		auto &to{readings[static_cast<std::size_t>(branch.to)]};
		switch (branch.kind)
		{
		case Kind::source:
			branch.current = branchCurrent(branch.emf, from.voltage, branch.resistance);
			from.sourceCurrent += branch.current;
			break;
		case Kind::load:
			branch.current = from.voltage / branch.resistance;
			from.loadCurrent += branch.current;
			break;
		case Kind::link:
			branch.current = branchCurrent(from.voltage, to.voltage, branch.resistance);
			from.linkCurrent += branch.current;
			to.linkCurrent -= branch.current;
			break;
		}
		if (branch.fuseAmps > 0 && std::abs(branch.current) > branch.fuseAmps * (1 + 1e-10))
		{
			branch.blown = true;
			opened = true;
		}
	}
	return opened;
}

void LowVoltageCircuit::Update(bool const batteryOn)
{
	// Every retry has at least one fewer conducting branch. Publish only the final readings.
	do
	{
		updateVoltages(batteryOn);
	} while (updateCurrents(batteryOn));
}

} // namespace physics
