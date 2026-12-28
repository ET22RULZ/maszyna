/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/leadacidbattery.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace physics
{
namespace
{
using Battery = LeadAcidBattery;

bool validRelay(Battery::Config const &c)
{
	return c.continuousCurrent > 0 && c.peakCurrent >= c.continuousCurrent && c.overloadDelay >= 0
	    && c.minCellVoltage > 0 && c.minCellVoltage < c.resetCellVoltage && c.resetCellVoltage < c.maxCellVoltage
	    && c.minSoc >= 0 && c.minSoc < c.resetSoc && c.resetSoc <= c.maxSoc
	    && c.ocv.back().cellVoltage >= c.resetCellVoltage;
}

bool validDefinition(Battery::Config const &c, bool const internalRelay)
{
	auto const values = {c.capacityAh, c.cellOhmicResistance, c.cellPolarizationResistance, c.timeConstant, c.temperatureC,
	                     c.continuousCurrent, c.peakCurrent, c.overloadDelay, c.chargeCurrent, c.chargeEfficiency,
	                     c.minCellVoltage, c.maxCellVoltage, c.resetCellVoltage, c.minSoc, c.maxSoc, c.resetSoc};
	if (!std::ranges::all_of(values, [](double value) { return std::isfinite(value); }))
		return false;
	return c.sectionCount > 0 && c.cellsPerSection > 0 && c.capacityAh > 0 && c.cellOhmicResistance > 0
	    && c.cellPolarizationResistance >= 0 && c.timeConstant > 0 && c.peakCurrent > 0 && c.chargeCurrent >= 0
	    && c.chargeEfficiency > 0 && c.chargeEfficiency <= 1 && c.minCellVoltage >= 0 && c.minCellVoltage < c.maxCellVoltage
	    && c.thermal.Valid() && std::isfinite(c.resistanceTemperatureSlope) && c.resistanceTemperatureSlope >= 0
	    && c.maxSoc > 0 && c.maxSoc <= 1 && thevenin::ValidCurve(c.ocv) && (!internalRelay || validRelay(c));
}

double polarization(Battery::Config const &config, double const previous, double const current, double const dt, double const factor)
{
	auto const target{current * config.cellPolarizationResistance * config.cellsPerSection * factor};
	return thevenin::Polarization(previous, target, dt, config.timeConstant);
}

double chargeRate(Battery::Config const &config, double const current)
{
	return -current * (current < 0 ? config.chargeEfficiency : 1.0) / 3600.0;
}

void advance(Battery::Config const &config, Battery::SectionState &section, double const current, double const dt,
             bool const internalRelay, double const capacity, double const factor)
{
	if (dt <= 0)
		return;
	section.polarizationVoltage = polarization(config, section.polarizationVoltage, current, dt, factor);
	auto const rate{chargeRate(config, current)};
	section.chargeAh = std::clamp(section.chargeAh + rate * dt, 0.0, capacity);
	section.overloadTime = internalRelay && thevenin::AboveLimit(current, config.continuousCurrent) ? section.overloadTime + dt : 0;
}

// All strings have the same number of cells and the same ohmic resistance. As bus voltage falls,
// another parallel string conducts at each distinct emf. Sort the voltages only, never the sections.
void combineStrings(Battery::Source &source, double const resistance)
{
	auto &segments{source.segments};
	std::ranges::sort(segments, std::greater<>{}, &Battery::Segment::emf);
	source.noLoadVoltage = segments.front().emf;
	std::size_t written{};
	double average{};
	for (std::size_t i = 0; i < segments.size(); ++i)
	{
		auto const upper{segments[i].emf};
		auto const lower{i + 1 < segments.size() ? segments[i + 1].emf : 0.0};
		auto const conducting{static_cast<double>(i + 1)};
		average += (upper - average) / conducting;
		if (lower != upper)
		{
			segments[written] = {average, resistance / conducting, lower, upper};
			++written;
		}
	}
	segments.resize(written);
}

} // namespace

bool LeadAcidBattery::Initialize(double const initialSoc)
{
	return Initialize(BatteryStart::Fixed(initialSoc, config.temperatureC));
}

bool LeadAcidBattery::Initialize(BatteryStart const &start)
{
	BatteryCondition condition;
	if (!validDefinition(config, hasRelay()) || !condition.Initialize(start))
		return false;
	auto const resistance{condition.ResistanceFactor(config.resistanceTemperatureSlope) * config.cellOhmicResistance};
	if (!std::isfinite(resistance) || resistance <= 0 || config.capacityAh * condition.capacitySOH <= 0)
		return false;
	state = {};
	state.condition = condition;
	state.sections.reserve(config.sectionCount);
	for (int i = 0; i < config.sectionCount; ++i)
	{
		auto const soc{start.SectionSoc(i)};
		state.sections.emplace_back(soc * capacityAh(), 0, condition.temperatureC, 0);
		if (hasRelay() && soc <= config.minSoc)
			state.trip = Trip::empty;
	}
	readIdle({}, state.lastPoint);
	return true;
}

double LeadAcidBattery::reserveAh() const
{
	auto const relay{hasRelay() ? config.minSoc * capacityAh() : 0.0};
	return std::max(relay, state.condition.UnavailableAh(config.capacityAh, config.thermal));
}

double LeadAcidBattery::resistanceFactor() const
{
	return state.condition.ResistanceFactor(config.resistanceTemperatureSlope);
}

int LeadAcidBattery::SectionCount() const
{
	return static_cast<int>(state.sections.size());
}

bool LeadAcidBattery::ValidConnection(Connection const connection) const
{
	auto const count{SectionCount()};
	if (count <= 0 || count != config.sectionCount)
		return false;
	auto const series{connection.sectionsInSeries};
	switch (connection.mode)
	{
	case Mode::isolated: return series == 0;
	case Mode::discharge: return series > 0 && count % series == 0 && (!state.cellShorted || series == count);
	case Mode::charging: return series == count;
	default: return false;
	}
}

int LeadAcidBattery::ParallelStrings(Connection const connection) const
{
	if (!ValidConnection(connection) || connection.mode == Mode::isolated)
		return 0;
	return SectionCount() / connection.sectionsInSeries;
}

double LeadAcidBattery::emf(SectionState const &section) const
{
	return config.cellsPerSection * thevenin::CellOcv(config.ocv, section.chargeAh / capacityAh()) - section.polarizationVoltage;
}

// The auxiliary bank is a single series string. Its first section loses one
// cell. Polarization and charge state remain normalized to the original section.
double LeadAcidBattery::sectionFraction(std::size_t const index) const
{
	return state.cellShorted && index == 0 ? 1 - 1.0 / config.cellsPerSection : 1.0;
}

double LeadAcidBattery::stringResistance(int const series) const
{
	auto const perCell{config.cellOhmicResistance * resistanceFactor()};
	if (state.cellShorted)
		return perCell * (static_cast<double>(config.cellsPerSection) * series - 1);
	return perCell * config.cellsPerSection * series;
}

double LeadAcidBattery::stringEmf(int const first, int const count) const
{
	double voltage{};
	for (int i = first; i < first + count; ++i)
		voltage += emf(state.sections[i]) * sectionFraction(i);
	return voltage;
}

double LeadAcidBattery::StateOfCharge() const
{
	if (state.sections.empty())
		return 0;
	double charge{};
	for (auto const &section : state.sections)
		charge += section.chargeAh;
	return charge / (capacityAh() * SectionCount());
}

double LeadAcidBattery::availableAh(Connection const connection, double const reserve) const
{
	auto const parallel{ParallelStrings(connection)};
	auto const series{connection.sectionsInSeries};
	double available{};
	for (int j = 0; j < parallel; ++j)
	{
		double weakest{capacityAh()};
		for (int k = 0; k < series; ++k)
			weakest = std::min(weakest, state.sections[j * series + k].chargeAh);
		available += std::max(0.0, weakest - reserve);
	}
	return available;
}

double LeadAcidBattery::RemainingCapacityAh(Connection const connection) const
{
	return availableAh(connection, 0);
}

double LeadAcidBattery::UsableCapacityAh(Connection const connection) const
{
	return availableAh(connection, reserveAh());
}

bool LeadAcidBattery::Describe(Connection const connection, Source &source) const
{
	source.segments.clear();
	source.noLoadVoltage = 0;
	if (!ValidConnection(connection))
		return false;
	if (connection.mode == Mode::isolated)
		return true;

	auto const series{connection.sectionsInSeries};
	auto const resistance{stringResistance(series)};
	if (!std::isfinite(resistance) || resistance <= 0)
		return false;
	source.segments.reserve(state.sections.size());
	for (int first = 0; first < SectionCount(); first += series)
	{
		auto const voltage{stringEmf(first, series)};
		if (!std::isfinite(voltage) || voltage <= 0)
		{
			source.segments.clear();
			return false;
		}
		source.segments.emplace_back(voltage, resistance, 0.0, voltage);
	}
	combineStrings(source, resistance);
	if (connection.mode == Mode::charging)
		source.segments.front().upperVoltage = std::numeric_limits<double>::max();
	return true;
}

void LeadAcidBattery::readIdle(Connection const connection, Point &point) const
{
	point.current = 0;
	point.voltage = 0;
	point.sections.resize(state.sections.size());
	double voltage{};
	int inString{};
	for (std::size_t i = 0; i < state.sections.size(); ++i)
	{
		auto const &section{state.sections[i]};
		auto const open{config.cellsPerSection * thevenin::CellOcv(config.ocv, section.chargeAh / capacityAh())};
		auto const fraction{sectionFraction(i)};
		point.sections[i] = {open * fraction, (open - section.polarizationVoltage) * fraction, 0};
		voltage += point.sections[i].terminalVoltage;
		++inString;
		if (inString == connection.sectionsInSeries)
		{
			point.voltage = std::max(point.voltage, voltage);
			voltage = 0;
			inString = 0;
		}
	}
}

bool LeadAcidBattery::resolvePoint(Input const &input, Result &result) const
{
	auto &point{result.point};
	auto const connection{input.connection};
	if (!Describe(connection, result.source))
		return false;
	readIdle(connection, point);
	if (input.current == 0)
		return true;
	if (connection.mode == Mode::isolated || (input.current < 0) != (connection.mode == Mode::charging))
		return false;

	auto const &segments{result.source.segments};
	auto const found{std::ranges::find_if(segments, [&input](Segment const &segment) {
		auto const voltage{segment.emf - input.current * segment.resistance};
		return voltage >= segment.lowerVoltage && voltage <= segment.upperVoltage;
	})};
	if (found == segments.end())
		return false;
	point.voltage = found->emf - input.current * found->resistance;
	point.current = input.current;
	auto const series{connection.sectionsInSeries};
	auto const resistance{config.cellOhmicResistance * resistanceFactor() * config.cellsPerSection};
	auto const equalShare{input.current / ParallelStrings(connection)};
	double total{};
	for (int first = 0; first < SectionCount(); first += series)
	{
		auto const current{segments.size() == 1 ? equalShare
		    : std::max(0.0, (stringEmf(first, series) - point.voltage) / (series * resistance))};
		total += current;
		for (int k = 0; k < series; ++k)
		{
			auto &reading{point.sections[first + k]};
			reading.current = current;
			reading.terminalVoltage -= current * resistance * sectionFraction(first + k);
		}
	}
	return thevenin::ValidPoint(point) && std::abs(total - input.current) <= 1e-8 * std::max(1.0, std::abs(input.current));
}

// At constant current, charge and polarization each vary monotonically during a step. Taking the
// worst value of each gives a conservative bound even if they move in opposite directions.
double LeadAcidBattery::voltageMargin(SectionState const &section, double const current, double const dt, bool const charging) const
{
	auto const soc{(section.chargeAh + chargeRate(config, current) * dt) / capacityAh()};
	auto const factor{resistanceFactor()};
	auto const end{polarization(config, section.polarizationVoltage, current, dt, factor)};
	auto const worst{charging ? std::min(section.polarizationVoltage, end) : std::max(section.polarizationVoltage, end)};
	auto const volts{thevenin::CellOcv(config.ocv, soc) - current * config.cellOhmicResistance * factor - worst / config.cellsPerSection};
	return charging ? config.maxCellVoltage - volts : volts - config.minCellVoltage;
}

double LeadAcidBattery::sectionLimit(SectionState const &section, double const dt, bool const charging) const
{
	auto const room{charging ? config.maxSoc * capacityAh() - section.chargeAh
	                         : section.chargeAh - reserveAh()};
	if (room <= 0)
		return 0;
	auto const pulse{config.overloadDelay > 0 && section.overloadTime + dt <= config.overloadDelay};
	double limit{hasRelay() && !pulse ? config.continuousCurrent : config.peakCurrent};
	if (charging)
		limit = config.chargeCurrent;
	if (dt > 0)
		limit = std::min(limit, room * 3600.0 / dt / (charging ? config.chargeEfficiency : 1.0));
	return thevenin::SafeBound(limit, [this, &section, dt, charging](double value) {
		return voltageMargin(section, charging ? -value : value, dt, charging) >= 0;
	});
}

LeadAcidBattery::Limits LeadAcidBattery::CurrentLimits(Connection const connection, double const dt) const
{
	if (!ValidConnection(connection) || connection.mode == Mode::isolated || dt < 0 || !std::isfinite(dt)
	    || state.trip == Trip::invalidCircuit)
		return {};
	if (connection.mode == Mode::charging)
	{
		double limit{config.chargeCurrent};
		for (auto const &section : state.sections)
			limit = std::min(limit, sectionLimit(section, dt, true));
		return {0, limit};
	}
	if (state.trip != Trip::none)
		return {};

	// The strongest string may reach its limit before the weaker ones start conducting.
	auto const series{connection.sectionsInSeries};
	auto const resistance{stringResistance(series)};
	double minimumVoltage{};
	for (int first = 0; first < SectionCount(); first += series)
	{
		double limit{config.peakCurrent};
		for (int k = 0; k < series; ++k)
			limit = std::min(limit, sectionLimit(state.sections[first + k], dt, false));
		minimumVoltage = std::max(minimumVoltage, stringEmf(first, series) - resistance * limit);
	}
	double total{};
	for (int first = 0; first < SectionCount(); first += series)
		total += std::max(0.0, (stringEmf(first, series) - minimumVoltage) / resistance);
	return {total, 0};
}

bool LeadAcidBattery::CanSupply(Connection const connection) const
{
	return connection.mode == Mode::discharge && CurrentLimits(connection, 0).discharge > 0;
}

void LeadAcidBattery::checkSection(std::size_t const index, Result &result) const
{
	auto const current{result.point.sections[index].current};
	if (current == 0)
		return;
	auto const &section{state.sections[index]};
	bool const charging{current < 0};
	auto const stop = [&result, index, charging](double time, Trip trip) {
		if (time > result.appliedTime || (time == result.appliedTime && result.limitingSection.has_value()))
			return;
		result.appliedTime = time;
		result.trip = charging ? Trip::none : trip;
		result.chargeStopped = charging;
		result.limitingSection = index;
	};
	if (thevenin::AboveLimit(current, config.peakCurrent) || thevenin::AboveLimit(-current, config.chargeCurrent))
	{
		stop(0, Trip::overcurrent);
		return;
	}
	auto const target{charging ? config.maxSoc * capacityAh() : reserveAh()};
	stop(std::max(0.0, (target - section.chargeAh) / chargeRate(config, current)), Trip::empty);
	auto const safe = [this, &section, current, charging](double time) {
		return voltageMargin(section, current, time, charging) >= 0;
	};
	if (!safe(result.appliedTime))
		stop(thevenin::SafeBound(result.appliedTime, safe), Trip::lowVoltage);
	if (hasRelay() && thevenin::AboveLimit(current, config.continuousCurrent))
	{
		// Repeated 10 ms steps can end a few ulps short of the relay setting.
		auto const remaining{std::max(0.0, config.overloadDelay - section.overloadTime)};
		if (remaining <= result.appliedTime + 1e-12 * config.overloadDelay)
			stop(std::min(remaining, result.appliedTime), Trip::overload);
	}
}

bool LeadAcidBattery::Evaluate(Input const &input, Result &result) const
{
	if (!std::isfinite(input.current) || !std::isfinite(input.dt) || input.dt < 0 || !ValidConnection(input.connection))
		return false;
	result.appliedTime = input.dt;
	result.trip = Trip::none;
	result.chargeStopped = false;
	result.limitingSection.reset();
	if (input.current != 0 && (state.trip == Trip::invalidCircuit || (state.trip != Trip::none && input.current > 0)))
		return false;
	if (!resolvePoint(input, result))
		return false;
	for (std::size_t i = 0; i < state.sections.size(); ++i)
		checkSection(i, result);
	if (result.appliedTime == 0 && result.limitingSection)
		readIdle(input.connection, result.point);
	return std::isfinite(result.point.voltage * result.point.current * result.appliedTime);
}

bool LeadAcidBattery::advanceTemperature(Result const &result, double const dt)
{
	if (config.thermal.heatCapacity == 0)
		return true;
	auto const time{result.appliedTime};
	auto const factor{resistanceFactor()};
	auto const ohms{config.cellOhmicResistance * config.cellsPerSection * factor};
	auto const branch{config.cellPolarizationResistance * config.cellsPerSection * factor};
	double heating{};
	double idle{};
	for (std::size_t i = 0; i < state.sections.size(); ++i)
	{
		auto const amps{result.point.sections[i].current};
		auto const volts{state.sections[i].polarizationVoltage};
		auto const loss{amps * amps * ohms + config.thermal.PolarizationLoss(volts, amps, branch, config.timeConstant, time)};
		heating += sectionFraction(i) * loss;
		if (time < dt)
		{
			auto const end{polarization(config, volts, amps, time, factor)};
			idle += sectionFraction(i) * config.thermal.PolarizationLoss(end, 0, branch, config.timeConstant, dt - time);
		}
	}
	auto condition{state.condition};
	condition.Advance(config.thermal, heating, time);
	condition.Advance(config.thermal, idle, dt - time);
	auto const resistance{condition.ResistanceFactor(config.resistanceTemperatureSlope) * config.cellOhmicResistance};
	if (!condition.Valid() || !std::isfinite(resistance) || resistance <= 0)
		return false;
	state.condition = condition;
	return true;
}

bool LeadAcidBattery::Update(Input const &input, Result &result)
{
	if (!Evaluate(input, result))
		return false;
	if (input.dt == 0)
		return true;
	auto const time{result.appliedTime};
	auto const factor{resistanceFactor()};
	auto const floorAh{reserveAh()};
	if (!advanceTemperature(result, input.dt))
		return false;
	for (std::size_t i = 0; i < state.sections.size(); ++i)
	{
		auto &section{state.sections[i]};
		auto const current{result.point.sections[i].current};
		// Stop exactly on the available charge boundary, without discarding cold charge.
		auto const drained{current > 0 && time > 0 && time >= (section.chargeAh - floorAh) / -chargeRate(config, current)};
		advance(config, section, current, time, hasRelay(), capacityAh(), factor);
		if (!hasRelay() && drained)
			section.chargeAh = floorAh;
		advance(config, section, 0, input.dt - time, hasRelay(), capacityAh(), factor);
		section.temperatureC = state.condition.temperatureC;
	}
	auto const energy{result.point.voltage * result.point.current * time / 3.6e6};
	state.deliveredKwh += std::max(0.0, energy);
	state.receivedKwh += std::max(0.0, -energy);
	if (hasRelay() && result.trip != Trip::none)
	{
		state.trip = result.trip;
		state.limitingSection = result.limitingSection;
	}
	if (result.limitingSection || input.current == 0)
		readIdle(input.connection, state.lastPoint);
	else
		state.lastPoint = result.point;
	return true;
}

void LeadAcidBattery::OpenCircuit(Connection const connection)
{
	readIdle(ValidConnection(connection) ? connection : Connection{}, state.lastPoint);
}

void LeadAcidBattery::TripCircuit()
{
	state.trip = Trip::invalidCircuit;
	state.limitingSection.reset();
	readIdle({}, state.lastPoint);
}

bool LeadAcidBattery::ResetProtection()
{
	if (!hasRelay() || state.sections.empty() || state.trip == Trip::invalidCircuit || Current() != 0)
		return false;
	for (auto const &section : state.sections)
	{
		if (section.chargeAh < config.resetSoc * capacityAh() || emf(section) < config.resetCellVoltage * config.cellsPerSection)
			return false;
	}
	state.trip = Trip::none;
	state.limitingSection.reset();
	for (auto &section : state.sections)
		section.overloadTime = 0;
	return true;
}

bool LeadAcidBattery::RestoreSnapshot(Snapshot const &snapshot)
{
	auto const count{state.sections.size()};
	if (snapshot.cellShorted && (hasRelay() || (count == 1 && config.cellsPerSection == 1)))
		return false;
	auto const &condition{snapshot.condition};
	auto const capacity{config.capacityAh * condition.capacitySOH};
	auto const resistance{condition.ResistanceFactor(config.resistanceTemperatureSlope) * config.cellOhmicResistance};
	if (!condition.Valid() || capacity <= 0 || !std::isfinite(resistance) || resistance <= 0)
		return false;
	if (!hasRelay() && snapshot.trip != Trip::none && snapshot.trip != Trip::invalidCircuit)
		return false;
	if (count == 0 || snapshot.sections.size() != count || snapshot.lastPoint.sections.size() != count
	    || (snapshot.limitingSection && (*snapshot.limitingSection >= count || snapshot.trip == Trip::none || snapshot.trip == Trip::invalidCircuit))
	    || !thevenin::ValidPoint(snapshot.lastPoint) || !std::isfinite(snapshot.deliveredKwh) || snapshot.deliveredKwh < 0
	    || !std::isfinite(snapshot.receivedKwh) || snapshot.receivedKwh < 0)
		return false;
	for (auto const &section : snapshot.sections)
	{
		if ((!hasRelay() && section.temperatureC != condition.temperatureC) || !std::isfinite(section.chargeAh)
		    || section.chargeAh < 0 || section.chargeAh > capacity
		    || !std::isfinite(section.polarizationVoltage) || !std::isfinite(section.temperatureC)
		    || !std::isfinite(section.overloadTime) || section.overloadTime < 0 || (!hasRelay() && section.overloadTime != 0)
		    || config.cellsPerSection * thevenin::CellOcv(config.ocv, section.chargeAh / capacity) <= section.polarizationVoltage)
			return false;
	}
	state = snapshot;
	return true;
}

} // namespace physics
