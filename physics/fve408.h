/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/
#pragma once

#include <algorithm>
#include <cmath>

namespace fve408
{
// Existing handle coordinates (also used by cabs, the AI and saved games).
// 3WE 0159-2 II, fig. 43: 2 = running, 6 = EP max, 7 = P running,
// 8 = lap, 9 = emergency. Coordinate 8 is halfway down the exhaust port.
inline constexpr double epMax{5.0};
inline constexpr double running{6.0};
inline constexpr double lap{7.0};
inline constexpr double emergency{9.0};
inline constexpr double off{10.0};
inline constexpr int steps{20};
inline constexpr double step{epMax / steps};

inline double Position(double const value)
{
	if (value <= epMax)
		return std::round(std::max(value, 0.0) / step) * step;
	if (value < running || value > emergency)
		return std::round(value);
	return value;
}

// NH contacts 1-2 and 3-4, 5-6, 7-8 close at steps 2, 14 and 18.
// The brake command carries TUHEX in its integer part and EP1 in the fraction.
inline double Demand(double const position)
{
	if (position <= 0.0 || position > epMax)
		return 0.0;
	int const notch{static_cast<int>(position / step)};
	int const stage{(notch >= 2) + (notch >= 14) + (notch >= 18)};
	// An exact 4 would select a non-existent ED IV with zero EP.
	if (notch == steps)
		return std::nextafter(4.0, 3.0);
	return stage + static_cast<double>(notch) / steps;
}
} // namespace fve408
