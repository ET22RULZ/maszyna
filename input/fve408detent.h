/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/
#pragma once

#include "physics/fve408.h"

#include <initializer_list>

namespace fve408
{
// A drag, like a held key, ends at the next physical stop. Absolute
// controller axes are independent of this and can select any position.
inline double Drag(double const start, double const requested)
{
	if (start == off)
		return off;
	double const position{Position(requested)};
	if (position > start)
	{
		for (double const stop : {epMax, running, lap, emergency})
			if (start < stop)
				return std::min(position, stop);
		return emergency;
	}
	for (double const stop : {lap, running, epMax})
		if (start > stop)
			return std::max(position, stop);
	return position;
}

// One press operates only one range. A repeat can never leave its end,
// even with a large time step. A tap in EP always selects a whole notch.
class KeyDetent
{
public:
	double Move(double current, bool increase, bool pressed, double travel)
	{
		auto const direction{increase ? 1 : -1};
		if (pressed)
		{
			active = direction;
			remainder = 0.0;
		}
		if (active != direction || current == off)
			return current;

		if ((current == epMax && increase) || (current == running && !increase))
		{
			active = 0;
			return increase ? running : epMax;
		}

		if (current <= epMax)
		{
			remainder += pressed ? step : travel;
			auto const distance{std::floor(remainder / step) * step};
			remainder -= distance;
			current = std::clamp(current + direction * distance, 0.0, epMax);
			if (current == (increase ? epMax : 0.0))
				active = 0;
			return current;
		}

		// 16 degrees from running to lap, 32 from lap to emergency.
		auto const limit{Drag(current, increase ? emergency : 0.0)};
		if (travel >= std::abs(limit - current))
		{
			active = 0;
			return limit;
		}
		return current + direction * travel;
	}

private:
	int active{0};
	double remainder{0.0};
};
} // namespace fve408
