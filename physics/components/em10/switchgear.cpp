/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/em10/switchgear.h"

#include <algorithm>
#include <cmath>

namespace physics::em10
{

bool Switchgear::StepSelector(int const step, double const speed, bool const currentFlowing)
{
	if (step != 1 && step != -1)
	{
		return false;
	}
	auto const next{state.selector + step};
	if (next < -4 || next > 4)
	{
		return false;
	}
	// PBN protects the physical reverser. PA <-> P1.2 and TA <-> T1.2
	// are allowed on the move at NJH zero (III N 3.12).
	if ((state.selector == 0 || next == 0) && (std::abs(speed) >= 2.0 || currentFlowing))
	{
		return false;
	}
	state.selector = next;
	return true;
}

bool Switchgear::SetGroups(bool const close, bool const permitted)
{
	if (close && (state.selector != 0 || !permitted || state.nul || (state.pn[0] && state.pn[1])))
	{
		return false;
	}
	state.armed = close;
	return true;
}

std::array<bool, 2> Switchgear::Groups(int const cab) const
{
	if (!state.armed || cab == 0)
	{
		return {};
	}
	if (std::abs(state.selector) <= 2)
	{
		return {!state.pn[0], !state.pn[1]};
	}
	// NK programme, notes 11 and 15. P1 and T2 select the same pair.
	auto const firstAtA{state.selector == 4 || state.selector == -3};
	auto const first{firstAtA == (cab > 0)};
	return {first && !state.pn[0], !first && !state.pn[1]};
}

bool Switchgear::CheckOvercurrent(std::array<double, 2> const &currents, double const lineCurrent)
{
	// 405E III N 2.3, 3.4.2 and 3.6. A fast fault can reach both pickups
	// before WS opens. PN remembers the affected pair independently of NUL.
	for (std::size_t i = 0; i < currents.size(); ++i)
	{
		state.nul |= currents[i] >= converterPickup;
		state.pn[i] |= currents[i] >= groupPickup;
	}
	if (state.nul || lineCurrent >= breakerPickup)
	{
		UpdateFilter(0.0, 0.0);
		return true;
	}
	return false;
}

bool Switchgear::ResetOvercurrent(bool const converter, std::array<bool, 2> const &motors)
{
	if (state.selector != 0 || state.armed)
	{
		return false;
	}
	bool reset{converter && state.nul};
	if (converter)
	{
		state.nul = false;
	}
	for (std::size_t i = 0; i < motors.size(); ++i)
	{
		if (motors[i] && state.pn[i])
		{
			state.pn[i] = false;
			reset = true;
		}
	}
	return reset;
}

double Switchgear::UpdateFilter(double const dt, double const supply)
{
	if (!(supply > 0.0))
	{
		// No hold-up model for the discharge circuit yet.
		state.voltage = 0.0;
		state.bypass = false;
		state.armed = false;
		return 0.0;
	}
	if (!(dt > 0.0))
	{
		return 0.0;
	}
	if (state.bypass)
	{
		state.voltage = supply;
		state.bypass = supply >= pickupVoltage;
		return 0.0;
	}
	// RF1 and RF2 in series until PCF picks up. The ideal SCF contact
	// completes the charge. Account for all the charge drawn in the step.
	auto const initial{state.voltage};
	auto const tau{config.resistance * config.capacitance};
	state.voltage += (supply - initial) * -std::expm1(-dt / tau);
	state.bypass = supply >= pickupVoltage && state.voltage >= pickupVoltage;
	if (state.bypass)
	{
		state.voltage = supply;
	}
	return config.capacitance * std::max(0.0, state.voltage - initial) / dt;
}

bool Switchgear::Restore(State const &saved)
{
	if (saved.selector < -4 || saved.selector > 4 || !std::isfinite(saved.voltage) || saved.voltage < 0.0 ||
	    saved.voltage > 10000.0 || saved.bypass != (saved.voltage >= pickupVoltage) ||
	    (saved.nul && (saved.voltage != 0.0 || saved.armed)) || (saved.armed && saved.pn[0] && saved.pn[1]))
	{
		return false;
	}
	state = saved;
	return true;
}

} // namespace physics::em10
