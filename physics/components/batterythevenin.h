/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/components/storageport.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

namespace physics::thevenin
{
struct OcvPoint
{
	double soc{};
	double cellVoltage{};
};

inline bool ValidCurve(std::vector<OcvPoint> const &curve)
{
	if (curve.size() < 2 || curve.front().soc != 0 || curve.back().soc != 1)
		return false;
	double previousSoc{-1};
	double previousVoltage{0};
	for (auto const &point : curve)
	{
		if (!std::isfinite(point.soc) || point.soc <= previousSoc || !std::isfinite(point.cellVoltage)
		    || point.cellVoltage <= 0 || point.cellVoltage < previousVoltage)
			return false;
		previousSoc = point.soc;
		previousVoltage = point.cellVoltage;
	}
	return true;
}

inline double CellOcv(std::vector<OcvPoint> const &curve, double const soc)
{
	auto const upper{std::ranges::lower_bound(curve, soc, {}, &OcvPoint::soc)};
	if (upper == curve.begin())
		return upper->cellVoltage;
	if (upper == curve.end())
		return curve.back().cellVoltage;
	auto const &lower{*(upper - 1)};
	return std::lerp(lower.cellVoltage, upper->cellVoltage, (soc - lower.soc) / (upper->soc - lower.soc));
}

// Exact relaxation for a constant current over dt. Voltages can be per cell or per section.
inline double Polarization(double previous, double target, double dt, double timeConstant)
{
	return std::lerp(previous, target, -std::expm1(-dt / timeConstant));
}

// Currents reconstructed from the difference between two near-equal voltages can exceed
// an exact relay setting by a few ulps. A zero setting still disables charging altogether.
inline bool AboveLimit(double const current, double const limit)
{
	return current > limit && current - limit > 1e-10 * limit;
}

// Largest safe current or duration on a monotone interval.
template <class Predicate>
double SafeBound(double high, Predicate const &safe)
{
	if (safe(high))
		return high;
	double low{0};
	for (int i = 0; i < 48; ++i)
	{
		auto const mid{std::midpoint(low, high)};
		if (safe(mid))
			low = mid;
		else
			high = mid;
	}
	return low;
}

inline bool ValidPoint(StoragePort::Point const &point)
{
	return std::isfinite(point.voltage) && std::isfinite(point.current)
	    && std::ranges::all_of(point.sections, [](auto const &reading) {
		       return std::isfinite(reading.current) && std::isfinite(reading.terminalVoltage) && std::isfinite(reading.openCircuitVoltage);
	       });
}
} // namespace physics::thevenin
