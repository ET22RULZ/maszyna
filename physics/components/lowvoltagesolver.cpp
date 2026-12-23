/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/lowvoltagecircuit.h"
#include "physics/components/batterythevenin.h"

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

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddRotaryConverter(RotaryConverter::Config const &config,
                                                                                double const fuseAmps)
{
	RotaryConverter model;
	if (rotary || !model.Initialize(config))
		return std::nullopt;
	auto const id{AddSource(Bus::converter, 0, config.generatorResistance, fuseAmps)};
	if (id)
	{
		branches[*id].currentLimit = config.currentLimit;
		branches[*id].allowReverse = config.allowReverse;
		rotary.emplace(model, *id);
	}
	return id;
}

bool LowVoltageCircuit::SetRotarySupply(double const volts)
{
	if (!rotary || !std::isfinite(volts) || volts < 0)
		return false;
	rotary->supply = volts;
	return true;
}

bool LowVoltageCircuit::RestoreRotary(RotaryConverter::State const &saved)
{
	return rotary && rotary->model.RestoreSnapshot(saved);
}

bool LowVoltageCircuit::settleSources(bool const batteryOn, unsigned const iterationLimit)
{
	if (!rotary)
		return settle(batteryOn, iterationLimit);
	auto &machine{*rotary};
	auto &branch{branches[machine.branch]};
	auto const solve = [this, &machine, &branch, batteryOn, iterationLimit](double supply) {
		machine.port = machine.model.describe(supply, trialSeconds);
		branch.emf = machine.port.emf;
		branch.resistance = machine.port.resistance;
		return settle(batteryOn, iterationLimit);
	};
	if (!solve(machine.supply))
		return false;
	// A sagging line cannot draw power back from the drive motor. The LV armature
	// can still accept reverse current when wired through a closed contact.
	auto const backEmf{machine.model.Definition().motorConstant * machine.port.SpeedAt(branch.current)};
	if (machine.supply > 0 && backEmf > machine.supply)
		return solve(0);
	return true;
}

bool LowVoltageCircuit::advanceRotary(double const duration)
{
	if (!rotary)
		return true;
	auto &machine{*rotary};
	auto const &branch{branches[machine.branch]};
	auto const connected{branch.enabled && !branch.blown && branch.region != Region::blocked};
	auto const volts{connected ? Reading(branch.from).voltage : machine.port.emf};
	return machine.model.advance(machine.port, volts, branch.current, duration, balance.rotary);
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddBattery(Battery battery, double const fuseAmps)
{
	auto const *lead{std::get_if<AuxiliaryBattery>(&battery)};
	auto const series{lead ? lead->SectionCount() : 1};
	StoragePort::Source source;
	auto const describe = [series, &source](auto const &model) { return model.Describe({Mode::discharge, series}, source); };
	if (!std::visit(describe, battery) || source.segments.size() != 1)
		return std::nullopt;
	auto const &segment{source.segments.front()};
	auto const id{AddSource(Bus::battery, segment.emf, segment.resistance, fuseAmps)};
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
	if (!branch.enabled || branch.blown || branch.region == Region::blocked)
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
		auto const limits{std::visit([&input](auto const &model) {
			return model.CurrentLimits(input.connection, input.dt);
		}, pack.model)};
		auto const limit{input.current > 0 ? limits.discharge : limits.charge};
		if (pack.trial.limitingSection && pack.trial.appliedTime > 0)
			duration = std::min(duration, pack.trial.appliedTime);
		else if (pack.trial.limitingSection || thevenin::AboveLimit(std::abs(input.current), limit))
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
	for (auto const &branch : branches)
	{
		auto const energy{Reading(branch.from).voltage * branch.current * seconds};
		if (branch.pack)
			balance.batteryJ += energy;
		else if (branch.kind == Kind::source)
			balance.sourceJ += energy;
		else if (branch.kind == Kind::link)
		{
			balance.wireJ += branch.current * branch.current * branch.resistance * seconds;
			auto const drop{Reading(branch.from).voltage - Reading(branch.to).voltage};
			auto const loss{branch.region == Region::limited ? drop - branch.current * branch.resistance : branch.emf};
			balance.chargerJ += loss * branch.current * seconds;
		}
		else
			balance.loadJ += energy;
	}
}

bool LowVoltageCircuit::advanceInterval(bool const batteryOn, double seconds, unsigned const iterationLimit)
{
	for (auto const &pack : packs)
		branches[pack.branch].region = Region::linear;
	// Sample the isolated generator before applying the BAC winding load.
	// Recheck pickup while the armature is still travelling.
	if (charger && charger->state.bac && !ContactorAt(*charger->state.bac).Closed())
		branches[*charger->state.bac].enabled = false;

	trialSeconds = prepareContacts(seconds);
	// Each retry opens a branch or consumes time. Never advance the stores during a network trial.
	for (;;)
	{
		prepareCompressor();
		if (!preparePacks() || !settleSources(batteryOn, iterationLimit))
			return false;
		bool opened{};
		// All windings see the same pre-switch network. Resolve a shortened step
		// because the mean winding current depends on the interval length.
		auto duration{trialSeconds};
		if (prepareRelay(duration))
			continue;
		for (auto const &coil : windings)
			duration = std::min(duration, evaluate(coil, trialSeconds).duration);
		if (duration < trialSeconds)
		{
			trialSeconds = duration;
			continue;
		}
		if (!checkPacks(duration, opened))
			return false;
		if (opened)
			continue;
		if ((rotary || !windings.empty()) && duration < trialSeconds)
		{
			trialSeconds = duration;
			continue;
		}
		for (auto &branch : branches)
		{
			if (branch.fuseAmps > 0 && thevenin::AboveLimit(std::abs(branch.current), branch.fuseAmps))
			{
				branch.blown = true;
				opened = true;
			}
		}
		if (opened)
			continue;
		if (seconds == 0)
			return true;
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
		if (duration <= 0 || seconds - duration == seconds)
			return false;
		seconds -= duration;
		trialSeconds = prepareContacts(seconds);
		prepareCompressor();
		if (seconds == 0)
			return true;
	}
}

bool LowVoltageCircuit::advance(bool const batteryOn, double const seconds, unsigned const iterationLimit)
{
	auto limit{rotary ? std::min(maxStep, rotary->model.maxStep()) : maxStep};
	if (pump)
		limit = std::min(limit, compressorStep());
	limit = loadStep(limit);
	if ((!rotary && packs.empty() && windings.empty() && bulbs.empty() && drives.empty()) || seconds <= limit)
		return advanceInterval(batteryOn, seconds, iterationLimit);
	// Divide a long frame evenly. Avoid a trailing epsilon-sized pulse after an exact multiple.
	auto const count{std::ceil(seconds / limit)};
	if (!std::isfinite(count) || count > std::numeric_limits<unsigned>::max())
		return false;
	auto const dt{seconds / count};
	for (unsigned i = 0; i < static_cast<unsigned>(count); ++i)
	{
		if (!advanceInterval(batteryOn, dt, iterationLimit))
			return false;
	}
	return true;
}

bool LowVoltageCircuit::run(bool const batteryOn, double const seconds, std::span<SwitchEvent const> const events,
                            unsigned const iterationLimit)
{
	balance = {};
	double elapsed{};
	for (auto const &event : events)
	{
		if (!std::isfinite(event.time) || event.time < elapsed || event.time > seconds || event.branch >= branches.size())
			return false;
		if (event.time > elapsed && !advance(batteryOn, event.time - elapsed, iterationLimit))
			return false;
		if (!SetEnabled(event.branch, event.enabled))
			return false;
		elapsed = event.time;
	}
	return advance(batteryOn, seconds - elapsed, iterationLimit);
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
	// Topology never changes during a solve. Keep the addresses of the registered packs stable.
	std::ranges::move(trial.windings, windings.begin());
	std::ranges::move(trial.bulbs, bulbs.begin());
	std::ranges::move(trial.drives, drives.begin());
	rotary = trial.rotary;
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
	return true;
}
} // namespace physics
