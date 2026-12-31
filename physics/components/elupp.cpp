/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <cmath>

bool physics::Elupp::ContactClosed() const
{
	return state.sampled && std::ranges::any_of(state.elapsed, [](double elapsed) { return elapsed >= responseTime; });
}

void physics::Elupp::Update(double const dt, double const voltage, double const speed, std::span<double const> const slips, bool const motoring)
{
	if (!Enabled() || voltage < 82.0 || voltage > 121.0 || slips.size() != state.speeds.size())
	{
		state = {};
		return;
	}
	if (dt <= 0.0)
		return;

	// CUP measures rim speed regardless of direction. A common acceleration
	// can trip the relays even when the four pickups agree.
	auto const previous{state.speeds};
	std::ranges::transform(slips, state.speeds.begin(), [speed](double slip) { return std::abs(speed + slip); });
	auto const [slow, fast]{std::ranges::minmax(state.speeds)};
	for (std::size_t i = 0; i < state.speeds.size(); ++i)
	{
		auto const rim{state.speeds[i]};
		// Allow for cancellation when differencing nearly equal rim speeds.
		constexpr double tolerance{1e-10};
		bool const differential{std::max(fast - rim, rim - slow) + tolerance >= 4.0 / 3.6};
		bool const acceleration{state.sampled && std::abs(rim - previous[i]) + tolerance >= 2.0 * dt};
		auto &elapsed{state.elapsed[i]};
		elapsed = differential || acceleration ? std::min(responseTime, elapsed + dt) : 0.0;
	}
	state.sampled = true;
	state.minimumCurrent = motoring && (state.minimumCurrent || ContactClosed());
}

// 3WE0159-2 II, pp. 130, 149. Only the local NO contacts feed the
// train wire. Never relay a received level back onto it. An unpowered D
// passes the wire, as does a non-permanent EW58 control jumper.
bool physics::Vehicle::Wire124() const
{
	if (elupp.ContactClosed())
		return true;
	for (auto const end : VehicleEnds)
	{
		auto const *link{&Couplers[end]};
		while (link->Connected && link->CouplingFlag.HasAll(Coupling::control) && link->control_type == "ew58")
		{
			auto const &next{*link->Connected};
			auto const entry{link->ConnectedEnd()};
			auto const &other{next.Couplers[entry]};
			if (&next == this || !other.CouplingFlag.HasAll(Coupling::control) || other.control_type != "ew58")
				break;
			if (next.elupp.ContactClosed())
				return true;
			link = &next.Couplers[Opposite(entry)];
		}
	}
	return false;
}
