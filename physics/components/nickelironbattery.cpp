/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/nickelironbattery.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace physics
{
namespace
{
using Battery = NickelIronBattery;

// Time average of an exponential between its endpoints, with x = duration / time constant.
// The series near zero avoids subtracting two nearly equal reciprocals every physics tick.
double meanValue(double const start, double const end, double const x)
{
	auto const weight{x < 1e-4 ? 0.5 + x / 12 : -1 / std::expm1(-x) - 1 / x};
	return std::lerp(start, end, weight);
}

bool validBranch(Battery::Branch const &branch)
{
	return std::isfinite(branch.resistance) && branch.resistance >= 0 && std::isfinite(branch.seconds) && branch.seconds > 0;
}

bool validDefinition(Battery::Config const &c)
{
	auto const values = {c.capacityAh, c.cellOhmicResistance, c.peakCurrent, c.chargeCurrent, c.minCellVoltage,
	                     c.maxCellVoltage, c.efficiencyEmpty, c.efficiencyFull, c.selfDischargePerDay, c.temperatureC,
	                     c.resistanceTemperatureSlope, c.leakageTemperatureSlope};
	return std::ranges::all_of(values, [](double value) { return std::isfinite(value); })
	    && c.thermal.Valid() && c.cellCount > 0 && c.capacityAh > 0 && c.cellOhmicResistance > 0 && c.peakCurrent > 0 && c.chargeCurrent >= 0
	    && c.minCellVoltage >= 0 && c.maxCellVoltage > c.minCellVoltage && c.efficiencyFull >= 0
	    && c.efficiencyFull <= c.efficiencyEmpty && c.efficiencyEmpty > 0 && c.efficiencyEmpty <= 1
	    && c.selfDischargePerDay >= 0 && c.selfDischargePerDay < 1 && c.temperatureC > -273.15
	    && c.resistanceTemperatureSlope >= 0 && c.leakageTemperatureSlope >= 0
	    && validBranch(c.charge.fast) && validBranch(c.charge.slow) && validBranch(c.discharge.fast)
	    && validBranch(c.discharge.slow) && thevenin::ValidCurve(c.ocv);
}
} // namespace

bool NickelIronBattery::Initialize(double const initialSoc)
{
	return Initialize(BatteryStart::Fixed(initialSoc, config.temperatureC));
}

bool NickelIronBattery::Initialize(BatteryStart const &start)
{
	BatteryCondition condition;
	if (!validDefinition(config) || !condition.Initialize(start) || !updateRates(condition))
		return false;
	state = {};
	state.condition = condition;
	state.cellCount = config.cellCount;
	state.capacityAh = config.capacityAh;
	state.cell.chargeAh = start.SectionSoc(0) * capacityAh();
	ready = true;
	OpenCircuit({});
	return true;
}

bool NickelIronBattery::updateRates(BatteryCondition const &condition)
{
	auto const degrees{condition.temperatureC - 20};
	auto const factor{condition.ResistanceFactor(config.resistanceTemperatureSlope)};
	auto const leakage{-std::log1p(-config.selfDischargePerDay) * std::exp(config.leakageTemperatureSlope * degrees) / 86400};
	auto const ohms{config.cellOhmicResistance * factor * config.cellCount};
	if (!condition.Valid() || config.capacityAh * condition.capacitySOH <= 0 || !std::isfinite(ohms) || ohms <= 0
	    || !std::isfinite(leakage) || !std::isfinite(config.ocv.back().cellVoltage * config.cellCount))
		return false;
	resistanceFactor = factor;
	leakageRate = leakage;
	return true;
}

double NickelIronBattery::unavailableAh() const
{
	return state.condition.UnavailableAh(config.capacityAh, config.thermal);
}

double NickelIronBattery::UsableCapacityAh(Connection const connection) const
{
	return std::max(0.0, RemainingCapacityAh(connection) - unavailableAh());
}

bool NickelIronBattery::ValidConnection(Connection const connection) const
{
	if (!ready)
		return false;
	if (connection.mode == Mode::isolated)
		return connection.sectionsInSeries == 0;
	return (connection.mode == Mode::discharge || connection.mode == Mode::charging) && connection.sectionsInSeries == 1;
}

double NickelIronBattery::RemainingCapacityAh(Connection const connection) const
{
	return ValidConnection(connection) && connection.mode != Mode::isolated ? state.cell.chargeAh : 0;
}

double NickelIronBattery::cellOcv(double const chargeAh) const
{
	return thevenin::CellOcv(config.ocv, chargeAh / capacityAh());
}

double NickelIronBattery::cellEmf(State const &cell) const
{
	return cellOcv(cell.chargeAh) - cell.fastVoltage - cell.slowVoltage;
}

double NickelIronBattery::resistance() const
{
	return config.cellOhmicResistance * resistanceFactor;
}

bool NickelIronBattery::Describe(Connection const connection, Source &source) const
{
	source.segments.clear();
	source.noLoadVoltage = 0;
	if (!ValidConnection(connection))
		return false;
	if (connection.mode == Mode::isolated)
		return true;
	auto const emf{cellEmf(state.cell) * activeCells()};
	if (!std::isfinite(emf) || emf <= 0)
		return false;
	source.noLoadVoltage = emf;
	auto const upper{connection.mode == Mode::charging ? std::numeric_limits<double>::max() : emf};
	source.segments.emplace_back(emf, resistance() * activeCells(), 0.0, upper);
	return true;
}

double NickelIronBattery::decayRate(double const current) const
{
	if (current >= 0)
		return leakageRate;
	return leakageRate - current * (config.efficiencyEmpty - config.efficiencyFull) / capacityAh() / 3600;
}

NickelIronBattery::State NickelIronBattery::predict(State const &start, double const current, double const dt) const
{
	// Linear charge acceptance eta(q) gives dq/dt = a - b*q in Ah/s, including self-discharge.
	// Keep the trial charge unclamped so a long step can be split at the first bound.
	auto const charging{current < 0};
	auto const a{-current * (charging ? config.efficiencyEmpty : 1.0) / 3600};
	auto const b{decayRate(current)};
	auto const duration{b > 0 ? -std::expm1(-b * dt) / b : dt};
	auto const &rc{charging ? config.charge : config.discharge};
	auto const relax = [this, current, dt](double previous, Branch const &branch) {
		return thevenin::Polarization(previous, current * resistanceFactor * branch.resistance, dt, branch.seconds);
	};
	return {start.chargeAh * std::exp(-b * dt) + a * duration,
	        relax(start.fastVoltage, rc.fast), relax(start.slowVoltage, rc.slow)};
}

// The port reports an instantaneous sample. Integrate the terminal voltage over the loaded
// interval for the energy counters, including any breakpoints of the piecewise-linear OCV.
double NickelIronBattery::pulseEnergy(double const current, double const dt) const
{
	if (current == 0 || dt == 0)
		return 0;
	auto const &start{state.cell};
	auto const end{predict(start, current, dt)};
	auto const &rc{current < 0 ? config.charge : config.discharge};
	auto const drop{current * resistance() + meanValue(start.fastVoltage, end.fastVoltage, dt / rc.fast.seconds)
	                + meanValue(start.slowVoltage, end.slowVoltage, dt / rc.slow.seconds)};
	auto const rate{decayRate(current)};
	double elapsed{};
	double previous{cellOcv(start.chargeAh)};
	double integral{};
	auto const &curve{config.ocv};
	for (std::size_t i = 0; i < curve.size(); ++i)
	{
		auto const &point{curve[end.chargeAh > start.chargeAh ? i : curve.size() - i - 1]};
		auto const q{point.soc * capacityAh()};
		if (q <= std::min(start.chargeAh, end.chargeAh) || q >= std::max(start.chargeAh, end.chargeAh))
			continue;
		auto const fraction{(q - start.chargeAh) / (end.chargeAh - start.chargeAh)};
		auto const time{rate > 0 ? -std::log1p(fraction * std::expm1(-rate * dt)) / rate : fraction * dt};
		integral += (time - elapsed) * meanValue(previous, point.cellVoltage, rate * (time - elapsed));
		previous = point.cellVoltage;
		elapsed = time;
	}
	integral += (dt - elapsed) * meanValue(previous, cellOcv(end.chargeAh), rate * (dt - elapsed));
	return (integral - drop * dt) * activeCells() * current / 3.6e6;
}

// Each component moves monotonically for fixed current. Bound them individually to cover
// opposite signs of the fast and slow residual voltages after a reversal.
NickelIronBattery::Limit NickelIronBattery::limit(double const current, double const dt) const
{
	auto const &start{state.cell};
	auto const end{predict(start, current, dt)};
	if (current < 0)
	{
		if (start.chargeAh >= capacityAh() || end.chargeAh >= capacityAh())
			return Limit::capacity;
		auto const upper{cellOcv(std::max(start.chargeAh, end.chargeAh)) - std::min(start.fastVoltage, end.fastVoltage)
		                 - std::min(start.slowVoltage, end.slowVoltage) - current * resistance()};
		return upper > config.maxCellVoltage ? Limit::voltage : Limit::none;
	}
	if (start.chargeAh <= unavailableAh() || end.chargeAh <= unavailableAh())
		return Limit::capacity;
	auto const lower{cellOcv(end.chargeAh) - std::max(start.fastVoltage, end.fastVoltage)
	                 - std::max(start.slowVoltage, end.slowVoltage) - current * resistance()};
	return lower < config.minCellVoltage ? Limit::voltage : Limit::none;
}

NickelIronBattery::Limits NickelIronBattery::CurrentLimits(Connection const connection, double const dt) const
{
	if (!ValidConnection(connection) || connection.mode == Mode::isolated || !std::isfinite(dt) || dt < 0
	    || state.trip == Trip::invalidCircuit)
		return {};
	if (connection.mode == Mode::charging && state.cell.chargeAh >= capacityAh())
		return {};
	if (connection.mode == Mode::charging)
		return {0, thevenin::SafeBound(config.chargeCurrent, [this, dt](double i) { return limit(-i, dt) == Limit::none; })};
	if (state.trip != Trip::none || state.cell.chargeAh <= unavailableAh())
		return {};
	return {thevenin::SafeBound(config.peakCurrent, [this, dt](double i) { return limit(i, dt) == Limit::none; }), 0};
}

bool NickelIronBattery::CanSupply(Connection const connection) const
{
	return CurrentLimits(connection, 0).discharge > 0;
}

void NickelIronBattery::readPoint(Connection const connection, double const current, Point &point) const
{
	auto const voltage{(cellEmf(state.cell) - current * resistance()) * activeCells()};
	point.current = current;
	point.voltage = connection.mode == Mode::isolated ? 0 : voltage;
	point.sections.resize(1);
	point.sections.front() = {cellOcv(state.cell.chargeAh) * activeCells(), voltage, current};
}

NickelIronBattery::Limit NickelIronBattery::pulse(double const current, double &time) const
{
	if (thevenin::AboveLimit(std::abs(current), current < 0 ? config.chargeCurrent : config.peakCurrent))
	{
		time = 0;
		return Limit::current;
	}
	// Keep the reason at the nearest unsafe trial. A later empty cell must not mask
	// an earlier voltage drop, or the remaining charge would be discarded.
	auto cause{Limit::none};
	time = thevenin::SafeBound(time, [this, current, &cause](double elapsed) {
		auto const boundary{limit(current, elapsed)};
		if (boundary != Limit::none)
			cause = boundary;
		return boundary == Limit::none;
	});
	return cause;
}

bool NickelIronBattery::evaluate(Input const &input, Result &result, State &next) const
{
	auto const current{input.current};
	auto const charging{current < 0};
	auto const mode{input.connection.mode};
	if (!std::isfinite(current) || !std::isfinite(input.dt) || input.dt < 0 || !Describe(input.connection, result.source))
		return false;
	if (current != 0 && (state.trip == Trip::invalidCircuit || mode == Mode::isolated || charging != (mode == Mode::charging)
	                     || (!charging && state.trip != Trip::none)))
		return false;

	result.appliedTime = input.dt;
	auto const cause{current == 0 ? Limit::none : pulse(current, result.appliedTime)};
	result.trip = Trip::none;
	result.limitingSection.reset();
	result.chargeStopped = charging && cause != Limit::none;
	if (cause != Limit::none)
		result.limitingSection = 0;
	if (!charging)
	{
		switch (cause)
		{
		case Limit::capacity: result.trip = Trip::empty; break;
		case Limit::current: result.trip = Trip::overcurrent; break;
		case Limit::voltage: result.trip = Trip::lowVoltage; break;
		case Limit::none: break;
		}
	}
	auto const time{result.appliedTime};
	readPoint(input.connection, result.limitingSection && time == 0 ? 0 : current, result.point);
	next = predict(state.cell, result.point.current, time);
	if (cause == Limit::capacity)
		next.chargeAh = charging ? capacityAh() : std::min(state.cell.chargeAh, unavailableAh());
	if (time < input.dt)
		next = predict(next, 0, input.dt - time);
	return thevenin::ValidPoint(result.point) && std::isfinite(result.point.voltage * result.point.current * time)
	    && std::isfinite(next.chargeAh) && std::isfinite(next.fastVoltage) && std::isfinite(next.slowVoltage);
}

bool NickelIronBattery::Evaluate(Input const &input, Result &result) const
{
	State next;
	return evaluate(input, result, next);
}

double NickelIronBattery::heatLoss(State const &start, double const current, double const seconds) const
{
	auto const &rc{current < 0 ? config.charge : config.discharge};
	auto const loss = [this, current, seconds](double volts, Branch const &branch) {
		return config.thermal.PolarizationLoss(volts, current, resistanceFactor * branch.resistance, branch.seconds, seconds);
	};
	return activeCells() * (current * current * resistance() + loss(start.fastVoltage, rc.fast) + loss(start.slowVoltage, rc.slow));
}

bool NickelIronBattery::advanceTemperature(Result const &result, double const dt)
{
	if (config.thermal.heatCapacity == 0)
		return true;
	auto condition{state.condition};
	auto const time{result.appliedTime};
	auto const amps{result.point.current};
	condition.Advance(config.thermal, heatLoss(state.cell, amps, time), time);
	if (time < dt)
	{
		auto const end{predict(state.cell, amps, time)};
		condition.Advance(config.thermal, heatLoss(end, 0, dt - time), dt - time);
	}
	if (!updateRates(condition))
		return false;
	state.condition = condition;
	return true;
}

bool NickelIronBattery::Update(Input const &input, Result &result)
{
	State next;
	if (!evaluate(input, result, next))
		return false;
	if (input.dt == 0)
		return true;
	auto const time{result.appliedTime};
	auto const energy{pulseEnergy(result.point.current, time)};
	if (!std::isfinite(energy) || !advanceTemperature(result, input.dt))
		return false;
	state.deliveredKwh += std::max(0.0, energy);
	state.receivedKwh += std::max(0.0, -energy);
	state.cell = next;
	if (result.trip != Trip::none && dischargeProtection == DischargeProtection::internal)
		state.trip = result.trip;
	if (result.limitingSection || input.current == 0)
		readPoint(input.connection, 0, state.lastPoint);
	else
		state.lastPoint = result.point;
	return true;
}

void NickelIronBattery::OpenCircuit(Connection const connection)
{
	if (ready)
		readPoint(ValidConnection(connection) ? connection : Connection{}, 0, state.lastPoint);
}

void NickelIronBattery::TripCircuit()
{
	state.trip = Trip::invalidCircuit;
	OpenCircuit({});
}

bool NickelIronBattery::ResetProtection()
{
	if (!ready || dischargeProtection == DischargeProtection::external || state.trip == Trip::invalidCircuit
	    || Current() != 0 || state.cell.chargeAh <= unavailableAh() || cellEmf(state.cell) <= config.minCellVoltage)
		return false;
	state.trip = Trip::none;
	return true;
}

bool NickelIronBattery::RestoreSnapshot(Snapshot const &snapshot)
{
	auto const &cell{snapshot.cell};
	if (snapshot.cellShorted && (dischargeProtection != DischargeProtection::external || config.cellCount <= 1))
		return false;
	if (!ready || snapshot.cellCount != config.cellCount || snapshot.capacityAh != config.capacityAh)
		return false;
	auto const capacity{config.capacityAh * snapshot.condition.capacitySOH};
	if (!snapshot.condition.Valid() || capacity <= 0 || !std::isfinite(cell.chargeAh) || cell.chargeAh < 0 || cell.chargeAh > capacity
	    || !std::isfinite(cell.fastVoltage) || !std::isfinite(cell.slowVoltage)
	    || thevenin::CellOcv(config.ocv, cell.chargeAh / capacity) <= cell.fastVoltage + cell.slowVoltage
	    || !std::isfinite(snapshot.deliveredKwh) || snapshot.deliveredKwh < 0
	    || !std::isfinite(snapshot.receivedKwh) || snapshot.receivedKwh < 0
	    || snapshot.lastPoint.sections.size() != 1 || !thevenin::ValidPoint(snapshot.lastPoint))
		return false;
	if (dischargeProtection == DischargeProtection::external && snapshot.trip != Trip::none && snapshot.trip != Trip::invalidCircuit)
		return false;
	if (!updateRates(snapshot.condition))
		return false;
	state = snapshot;
	return true;
}

} // namespace physics
