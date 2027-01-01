/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>

namespace physics::em10
{

// 405E, III N 2.4 and 3.9-10. Both pairs follow the same CBL order.
struct RheostaticBrake
{
	static constexpr int positions{6}; // 0H, H1 ... H5
	static constexpr double maximumForce{155000.0}; // N, four motors
	static constexpr double cutoff{2.0}; // km/h

	std::array<bool, 2> sh{};
	bool parallel{}; // SHR1 and SHR2
	double armature{}; // A per conducting group
	double field{}; // A per conducting group
	double force{}; // N for all participating axles
	double supplement{}; // fraction of full independent brake

	static double LocalDemand(double handle);
	void Update(double speed, double demand, std::array<bool, 2> const &enabled);
};

} // namespace physics::em10
