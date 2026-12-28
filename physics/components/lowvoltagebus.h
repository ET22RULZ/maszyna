/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>

namespace physics
{

// Battery terminals, control equipment and converter output share a common return.
enum class LowVoltageBus : std::size_t { battery, control, converter, starter, auxiliary, electronics, trainLine, count };

struct LowVoltageReading
{
	double voltage{};
	double sourceCurrent{}; // signed injection, negative for charging
	double loadCurrent{};
	double linkCurrent{}; // net current leaving via other buses
};

} // namespace physics
