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
#include <utility>

namespace physics
{
bool LowVoltageCircuit::isCoil(BranchId const id) const
{
	return id < branches.size() && branches[id].kind == Kind::coil;
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddContactor(Bus const bus, Contactor::Config const &config,
                                                                          double const fuseAmps)
{
	Contactor model;
	if (!model.Initialize(config))
		return std::nullopt;
	auto const id{add({Kind::coil, bus, bus, 0, config.resistance, fuseAmps, false})};
	if (id)
	{
		branches[*id].winding = windings.size();
		windings.emplace_back(std::move(model), *id);
	}
	return id;
}

std::optional<LowVoltageCircuit::BranchId> LowVoltageCircuit::AddContact(BranchId const coil, Bus const from, Bus const to,
                                                                        double const wireOhms, bool const normallyClosed,
                                                                        double const fuseAmps)
{
	if (!isCoil(coil) || wireOhms < 0)
		return std::nullopt;
	auto const id{Connect(from, to, wireOhms + ContactorAt(coil).Definition().contactResistance, fuseAmps)};
	if (id)
	{
		branches[*id].winding = branches[coil].winding;
		branches[*id].normallyClosed = normallyClosed;
	}
	return id;
}

Contactor const &LowVoltageCircuit::ContactorAt(BranchId const id) const
{
	return windings.at(branches.at(id).winding.value()).model;
}

bool LowVoltageCircuit::SetProgram(Program definition)
{
	auto const &rows{definition.rows};
	auto const hasRow = [&rows](Position const position) {
		return std::ranges::count(rows, position, &Row::position) == 1;
	};
	auto const valid = [this](Coils const &ids) {
		return std::ranges::all_of(ids, [this, &ids](BranchId id) {
			return isCoil(id) && !branches[id].managed && (!charger || charger->state.bac != id)
			    && std::ranges::count(ids, id) == 1;
		});
	};
	auto const validPhase = [&valid](Phase const &phase) {
		auto const mustClose = [&phase](BranchId id) {
			return std::ranges::find(phase.waitClosed, id) != phase.waitClosed.end();
		};
		return valid(phase.on) && valid(phase.waitClosed) && valid(phase.waitOpen)
		    && std::isfinite(phase.endFraction) && phase.endFraction >= 0 && phase.endFraction <= 1
		    && std::ranges::none_of(phase.waitOpen, mustClose);
	};
	if (HasProgram() || !hasRow({}))
		return false;
	for (auto const &row : rows)
	{
		if (!hasRow(row.position) || row.position.main < 0 || row.position.shunt < 0 || !valid(row.on)
		    || (row.position.main == 0 && !row.on.empty()))
			return false;
	}
	for (auto const &step : definition.transitions)
	{
		auto const matches = [&step](Transition const &other) { return step.from == other.from && step.to == other.to; };
		if (!hasRow(step.from) || !hasRow(step.to) || step.from == step.to || step.to.main == 0 || step.phases.empty()
		    || std::ranges::count_if(definition.transitions, matches) != 1)
			return false;
		if (!std::ranges::all_of(step.phases, validPhase)
		    || !std::ranges::is_sorted(step.phases, {}, &Phase::endFraction))
			return false;
	}
	program = std::move(definition);
	auto const own = [this](Coils const &ids) {
		for (auto const id : ids)
			branches[id].programmed = true;
	};
	for (auto const &row : program.rows)
		own(row.on);
	for (auto const &step : program.transitions)
		for (auto const &phase : step.phases)
			own(phase.on);
	command({});
	return true;
}

bool LowVoltageCircuit::RequestPosition(Position position, double const switchingSeconds)
{
	if (!HasProgram() || !std::isfinite(switchingSeconds) || switchingSeconds < 0)
		return false;
	if (position.main == 0)
		position = {};
	if (observed == position)
		return positionKnown;
	previous = positionKnown ? observed : Position{};
	observed = position;
	positionKnown = std::ranges::find(program.rows, position, &Row::position) != program.rows.end();
	switching = positionKnown && position.main != 0;
	switchingTime = switchingSeconds;
	switchingElapsed = 0;
	phaseIndex = 0;
	// A new notch supersedes the old timing plan, never an outstanding mechanical guard.
	if (!switching)
	{
		interlock.reset();
		applied = {};
		command({}, positionKnown ? switchingTime : 0);
	}
	return positionKnown;
}

bool LowVoltageCircuit::Synchronized() const
{
	return positionKnown && !switching && std::ranges::all_of(windings, [this](Winding const &coil) {
		auto const &branch{branches[coil.branch]};
		return !branch.programmed || branch.enabled == coil.model.Closed();
	});
}

void LowVoltageCircuit::command(Coils const &on, double const switchIn)
{
	for (auto &coil : windings)
	{
		auto &branch{branches[coil.branch]};
		if (!branch.programmed)
			continue;
		auto const enable{std::ranges::find(on, coil.branch) != on.end()};
		if (branch.enabled == enable)
			continue; // neither restart a held coil nor extend a pending movement
		branch.enabled = enable;
		coil.switchIn = 0;
		if (coil.model.Definition().startingContactor && enable != coil.model.Closed() && switchIn > 1e-12)
			coil.switchIn = switchIn;
	}
}

double LowVoltageCircuit::prepareContacts(double const seconds)
{
	for (auto &branch : branches)
		if (branch.kind == Kind::link && branch.winding)
			branch.enabled = windings[*branch.winding].model.Closed() != branch.normallyClosed;

	if (!switching)
		return seconds;
	auto const closed = [this](BranchId id) { return ContactorAt(id).Closed(); };
	auto const ready = [&closed](Phase const &phase) {
		return std::ranges::all_of(phase.waitClosed, closed) && std::ranges::none_of(phase.waitOpen, closed);
	};
	if (interlock && !ready(*interlock))
		return seconds;
	interlock.reset();
	auto const step{std::ranges::find_if(program.transitions, [this](Transition const &item) {
		return item.from == previous && item.to == observed;
	})};
	while (step != program.transitions.end() && phaseIndex < step->phases.size())
	{
		auto const &phase{step->phases[phaseIndex]};
		auto const wait{phase.endFraction * switchingTime - switchingElapsed};
		command(phase.on, wait);
		if (!ready(phase))
		{
			interlock = phase;
			return seconds;
		}
		if (wait > 1e-12)
			return std::min(seconds, wait);
		++phaseIndex;
	}
	command(std::ranges::find(program.rows, observed, &Row::position)->on, switchingTime - switchingElapsed);
	applied = observed;
	switching = false;
	return seconds;
}

Contactor::Trial LowVoltageCircuit::evaluate(Winding const &coil, double const seconds) const
{
	auto const &branch{branches[coil.branch]};
	auto const volts{Reading(branch.from).voltage};
	return coil.model.Evaluate(branch.Available() && volts > 0, volts, seconds, coil.switchIn, branch.faults.welded);
}
} // namespace physics
