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
#include <utility>

namespace physics
{
namespace
{
using Mode = StoragePort::Mode;
constexpr double maxStep{0.01}; // s, same as the normal vehicle physics step
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddBattery(Battery battery, double const fuseAmps)
{
	return AddBattery(Bus::battery, std::move(battery), fuseAmps);
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddBattery(Bus const bus, Battery battery, double const fuseAmps)
{
	if (bus == Bus::converter)
		return std::nullopt;
	auto const *lead{std::get_if<AuxiliaryBattery>(&battery)};
	auto const series{lead ? lead->SectionCount() : 1};
	StoragePort::Source source;
	auto const describe = [series, &source](auto const &model) { return model.Describe({Mode::discharge, series}, source); };
	if (!std::visit(describe, battery) || source.segments.size() != 1)
		return std::nullopt;
	auto const &segment{source.segments.front()};
	auto const id{AddSource(bus, segment.emf, segment.resistance, fuseAmps)};
	if (!id)
		return std::nullopt;
	branches[*id].pack = packs.size();
	packs.emplace_back(std::move(battery), *id, series, StoragePort::Result{});
	return id;
}

LowVoltageCircuit::Battery const &LowVoltageCircuit::BatteryAt(BranchId const id) const
{
	return packs.at(branches.at(id).pack.value()).model;
}

bool LowVoltageCircuit::preparePacks()
{
	for (auto &pack : packs)
	{
		auto const describe = [&pack](auto const &model) {
			return model.Describe({Mode::discharge, pack.series}, pack.trial.source);
		};
		if (!std::visit(describe, pack.model) || pack.trial.source.segments.size() != 1)
			return false;
		auto const &segment{pack.trial.source.segments.front()};
		auto &branch{branches[pack.branch]};
		if (std::visit([](auto const &model) { return model.TripReason() == StoragePort::Trip::invalidCircuit; }, pack.model))
			branch.region = Region::blocked;
		branch.emf = segment.emf;
		branch.resistance = segment.resistance;
	}
	return true;
}

StoragePort::Input LowVoltageCircuit::inputFor(Pack const &pack, double const duration) const
{
	auto const &branch{branches[pack.branch]};
	if (!branch.Available() || branch.region == Region::blocked)
		return {{}, 0, duration};
	auto const mode{branch.current < 0 ? Mode::charging : Mode::discharge};
	return {{mode, pack.series}, branch.current, duration};
}

bool LowVoltageCircuit::checkPacks(double &duration, bool &opened)
{
	// A battery is directly connected, without an imaginary series regulator. If a
	// physical limit interrupts a pulse, resolve the rest of the interval without it.
	auto const requested{duration};
	for (auto &pack : packs)
	{
		auto const input{inputFor(pack, requested)};
		auto const evaluate = [&pack, &input](auto const &model) {
			return model.Evaluate(input, pack.trial);
		};
		if (!std::visit(evaluate, pack.model))
			return false;
		if (input.current == 0)
			continue;
		// Evaluate already checked the requested pulse against every section, including
		// the hard current limit. Searching for the maximum possible current repeats it.
		if (pack.trial.limitingSection && pack.trial.appliedTime > 0)
			duration = std::min(duration, pack.trial.appliedTime);
		else if (pack.trial.limitingSection)
		{
			branches[pack.branch].region = Region::blocked;
			opened = true;
		}
	}
	return true;
}

bool LowVoltageCircuit::commitPacks(double const duration)
{
	for (auto &pack : packs)
	{
		auto const input{inputFor(pack, duration)};
		auto const stopped{pack.trial.limitingSection && pack.trial.appliedTime == duration};
		auto const commit = [&pack, &input](auto &model) { return model.Update(input, pack.trial); };
		if (!std::visit(commit, pack.model) || pack.trial.appliedTime < duration)
			return false;
		if (stopped)
			branches[pack.branch].region = Region::blocked;
	}
	return true;
}

void LowVoltageCircuit::account(double const seconds)
{
	++balance.intervals;
	balance.seconds += seconds;
	for (auto const &branch : branches)
	{
		auto const energy{Reading(branch.from).voltage * branch.current * seconds};
		if (branch.pack)
			balance.batteryJ += energy;
		else if (branch.kind == Kind::source)
			balance.sourceJ += energy;
		else if (branch.kind == Kind::link)
		{
			balance.wireJ += branch.current * branch.current * branch.LinkOhms() * seconds;
			auto const drop{Reading(branch.from).voltage - Reading(branch.to).voltage};
			auto const loss{branch.region == Region::limited ? drop - branch.current * branch.LinkOhms() : branch.emf};
			balance.chargerJ += loss * branch.current * seconds;
		}
		else
			balance.loadJ += energy;
	}
}

bool LowVoltageCircuit::Grid::solve()
{
	for (auto const &unit : units)
	{
		auto &net{*unit.circuit};
		net.prepareCompressor();
		if (!net.preparePacks())
			return false;
		net.prepareSources();
	}
	for (unsigned i = 0; i < iterationLimit; ++i)
	{
		if (!settle())
			return false;
		bool changed{};
		for (auto const &unit : units)
		{
			changed |= unit.circuit->isolateDrives();
			changed |= unit.circuit->setConversionVoltage();
		}
		// First solve the secondary at the new drive voltage, then match the primary draw.
		if (changed && !settle())
			return false;
		for (auto const &unit : units)
			changed |= unit.circuit->updateConversion();
		if (!changed)
			return true;
	}
	return false;
}

bool LowVoltageCircuit::commitInterval(double const duration)
{
	if (!advanceCompressor(duration) || !advanceRotary(duration) || !advanceLoads(duration) || !commitPacks(duration))
		return false;
	for (auto &coil : windings)
	{
		if (!coil.model.RestoreSnapshot(evaluate(coil, duration).next))
			return false;
		coil.switchIn = coil.switchIn > duration + 1e-12 ? coil.switchIn - duration : 0;
	}
	advanceRelay(duration);
	if (InTransition())
		switchingElapsed += duration;
	account(duration);
	accountSupplies(duration);
	return true;
}

bool LowVoltageCircuit::Grid::advanceInterval(double seconds)
{
	auto trial{seconds};
	for (auto const &unit : units)
	{
		auto &net{*unit.circuit};
		for (auto const &pack : net.packs)
			net.branches[pack.branch].region = Region::linear;
		if (net.charger && net.charger->state.bac && !net.ContactorAt(*net.charger->state.bac).Closed())
			net.branches[*net.charger->state.bac].enabled = false;
		trial = std::min(trial, net.prepareContacts(seconds));
	}
	// All vehicles share the earliest contact, battery cutoff and fuse event.
	for (;;)
	{
		for (auto const &unit : units)
			unit.circuit->trialSeconds = trial;
		if (!solve())
			return false;
		auto duration{trial};
		bool retry{};
		for (auto const &unit : units)
		{
			auto &net{*unit.circuit};
			retry |= net.prepareRelay(duration);
			for (auto const &coil : net.windings)
				duration = std::min(duration, net.evaluate(coil, trial).duration);
		}
		if (retry)
			continue;
		if (duration < trial)
		{
			trial = duration;
			continue;
		}
		for (auto const &unit : units)
			if (!unit.circuit->checkPacks(duration, retry))
				return false;
		if (retry)
			continue;
		for (auto const &unit : units)
			retry |= unit.circuit->checkFuses(duration);
		if (retry)
			continue;
		if (duration < trial && std::ranges::any_of(units, [](Unit const &u) {
			    return !u.circuit->machines.empty() || !u.circuit->windings.empty();
		    }))
		{
			trial = duration;
			continue;
		}
		if (seconds == 0)
			return true;
		if (duration <= 0 || seconds - duration == seconds)
			return false;
		for (auto const &cable : cables)
		{
			auto &first{*units[cable.first].circuit};
			auto &second{*units[cable.second].circuit};
			first.balance.exportedJ += first.Reading(cable.bus).voltage * cable.current * duration;
			second.balance.exportedJ -= second.Reading(cable.bus).voltage * cable.current * duration;
		}
		seconds -= duration;
		trial = seconds;
		bool melted{};
		for (auto const &unit : units)
		{
			auto &net{*unit.circuit};
			if (!net.commitInterval(duration))
				return false;
			melted |= net.advanceFuses(duration);
			trial = std::min(trial, net.prepareContacts(seconds));
			net.prepareCompressor();
		}
		if (seconds == 0 && !melted)
			return true;
	}
}

// With the disconnect open, one isothermal string can relax analytically for
// the whole interval. Exclude terminal loads, other feeds and dynamic equipment.
bool LowVoltageCircuit::isolatedBank() const
{
	if (packs.size() != 1 || !windings.empty() || !bulbs.empty() || !drives.empty() || pump || charger
	    || !machines.empty() || !supplies.empty() || starter)
		return false;
	auto const &pack{packs.front()};
	if (branches[pack.branch].from != Bus::battery
	    || std::visit([](auto const &model) { return model.config.thermal.heatCapacity != 0; }, pack.model))
		return false;
	return std::ranges::none_of(branches, [](Branch const &branch) {
		return !branch.pack && branch.kind != Kind::link && (branch.kind == Kind::source || branch.from == Bus::battery);
	});
}

double LowVoltageCircuit::stepLimit() const
{
	if (machines.empty() && packs.empty() && windings.empty() && bulbs.empty() && drives.empty() && !pump)
		return std::numeric_limits<double>::infinity();
	auto limit{maxStep};
	for (auto const &machine : machines)
		limit = std::min(limit, machine.model.maxStep());
	if (pump)
		limit = std::min(limit, compressorStep());
	return loadStep(limit);
}

bool LowVoltageCircuit::Grid::advance(double const seconds)
{
	auto limit{std::numeric_limits<double>::infinity()};
	for (auto const &unit : units)
		limit = std::min(limit, unit.circuit->stepLimit());
	if (seconds <= limit)
		return advanceInterval(seconds);
	auto const count{std::ceil(seconds / limit)};
	if (!std::isfinite(count) || count > std::numeric_limits<unsigned>::max())
		return false;
	if (units.size() == 1 && !units.front().batteryOn && units.front().circuit->isolatedBank())
		return advanceInterval(seconds) && advanceInterval(0); // publish the relaxed terminal voltage
	auto const dt{seconds / count};
	for (unsigned i = 0; i < static_cast<unsigned>(count); ++i)
		if (!advanceInterval(dt))
			return false;
	return true;
}

bool LowVoltageCircuit::UpdateConsist(std::span<Unit const> const units, std::span<Cable> const cables,
                                      double const seconds, unsigned const iterationLimit)
{
	if (units.empty() || !std::isfinite(seconds) || seconds < 0 || iterationLimit == 0)
		return false;
	std::vector<LowVoltageCircuit> copies;
	copies.reserve(units.size());
	std::vector<Unit> trials;
	for (auto const &unit : units)
	{
		if (!unit.circuit || std::ranges::count(units, unit.circuit, &Unit::circuit) != 1)
			return false;
		auto &copy{copies.emplace_back(*unit.circuit)};
		copy.balance = {};
		trials.emplace_back(&copy, unit.batteryOn);
	}
	for (auto const &cable : cables)
		if (cable.first >= units.size() || cable.second >= units.size() || cable.first == cable.second
		    || cable.bus == Bus::battery || cable.bus >= Bus::count || !(cable.ohms > 0)
		    || !std::isfinite(cable.ohms) || !std::isfinite(1 / cable.ohms))
			return false;
	std::vector<Cable> links(cables.begin(), cables.end());
	Grid grid{trials, links, iterationLimit};
	if (!grid.advance(seconds))
		return false;
	for (std::size_t i = 0; i < units.size(); ++i)
		units[i].circuit->accept(copies[i]);
	std::ranges::copy(links, cables.begin());
	return true;
}

bool LowVoltageCircuit::run(bool const batteryOn, double const seconds, std::span<SwitchEvent const> const events,
                            unsigned const iterationLimit)
{
	balance = {};
	std::array units{Unit{this, batteryOn}};
	Grid grid{units, {}, iterationLimit};
	double elapsed{};
	for (auto const &event : events)
	{
		if (!std::isfinite(event.time) || event.time < elapsed || event.time > seconds || event.branch >= branches.size())
			return false;
		if (event.time > elapsed && !grid.advance(event.time - elapsed))
			return false;
		if (!SetEnabled(event.branch, event.enabled))
			return false;
		elapsed = event.time;
	}
	return grid.advance(seconds - elapsed);
}

bool LowVoltageCircuit::Update(bool const batteryOn, double const seconds, std::span<SwitchEvent const> const events,
                              unsigned const iterationLimit)
{
	if (!std::isfinite(seconds) || seconds < 0 || iterationLimit == 0)
		return false;
	// Commit the entire caller step atomically, including fuses and mid-step switching.
	auto trial{*this};
	if (!trial.run(batteryOn, seconds, events, iterationLimit))
		return false;
	accept(trial);
	return true;
}

void LowVoltageCircuit::accept(LowVoltageCircuit &trial)
{
	// Topology never changes during a solve. Keep the addresses of the registered packs stable.
	std::ranges::move(trial.windings, windings.begin());
	std::ranges::move(trial.bulbs, bulbs.begin());
	std::ranges::move(trial.drives, drives.begin());
	std::ranges::move(trial.machines, machines.begin());
	charger = trial.charger;
	if (pump)
		pump->state = trial.pump->state;
	applied = trial.applied;
	switching = trial.switching;
	interlock = std::move(trial.interlock);
	phaseIndex = trial.phaseIndex;
	switchingElapsed = trial.switchingElapsed;
	std::ranges::move(trial.packs, packs.begin());
	std::ranges::move(trial.branches, branches.begin());
	readings = trial.readings;
	balance = trial.balance;
}
} // namespace physics
