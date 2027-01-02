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

std::array<bool, 2> Switchgear::RunningFans() const
{
	auto const both{state.fans == Fans::series || state.fans == Fans::parallel};
	return {both || state.fans == Fans::mw1, both || state.fans == Fans::mw2};
}

bool Switchgear::VentilationReady() const
{
	return !config.motorBlowers || (state.fans != Fans::off && state.fans != Fans::series);
}

std::array<bool, 2> Switchgear::availableGroups() const
{
	auto const running{RunningFans()};
	std::array<bool, 2> available{};
	for (std::size_t i = 0; i < available.size(); ++i)
	{
		auto const cooled{!config.motorBlowers || (VentilationReady() && running[i])};
		available[i] = cooled && !state.pn[i] && !state.osOpen[i];
	}
	return available;
}

void Switchgear::dropUncooledGroups()
{
	// A restored air supply or fan breaker cannot pick up a dropped SG.
	auto const available{availableGroups()};
	for (std::size_t i = 0; i < state.sg.size(); ++i)
	{
		state.sg[i] = state.sg[i] && available[i];
	}
	state.armed = state.sg[0] || state.sg[1];
}

bool Switchgear::SelectPaw(Paw const position)
{
	if (!config.motorBlowers || position == state.paw || state.fans != Fans::off || state.armed || state.selector != 0)
	{
		return false;
	}
	state.paw = position;
	return true;
}

bool Switchgear::ToggleDisconnector(std::size_t const pair)
{
	if (pair >= state.osOpen.size() || state.armed || state.selector != 0)
	{
		return false;
	}
	state.osOpen[pair] = !state.osOpen[pair];
	return true;
}

bool Switchgear::ToggleFanCutout(std::size_t const pair)
{
	if (!config.motorBlowers || pair >= state.fanCutout.size())
	{
		return false;
	}
	state.fanCutout[pair] = !state.fanCutout[pair];
	if (state.fanCutout[pair] && RunningFans()[pair])
	{
		// In series a single open circuit stops both fans. In parallel
		// the healthy motor retains its supply.
		if (state.fans == Fans::parallel)
		{
			state.fans = pair == 0 ? Fans::mw2 : Fans::mw1;
		}
		else
		{
			state.fans = Fans::off;
			state.seriesElapsed = 0.0;
		}
		dropUncooledGroups();
	}
	return true;
}

void Switchgear::UpdateFans(double const dt, bool const supply, bool const start, bool const stop)
{
	if (!config.motorBlowers)
	{
		return;
	}
	if (!supply || stop)
	{
		state.fans = Fans::off;
		state.seriesElapsed = 0.0;
		dropUncooledGroups();
		return;
	}
	// 405E III N 5.3. DSW starts the motors, the holding contact takes
	// over on release. PAW can bypass either failed motor for a new start.
	if (state.fans == Fans::off && start)
	{
		switch (state.paw)
		{
		case Paw::both:
			if (!state.fanCutout[0] && !state.fanCutout[1])
			{
				state.fans = Fans::series;
			}
			break;
		case Paw::mw1:
			state.fans = state.fanCutout[0] ? Fans::off : Fans::mw1;
			break;
		case Paw::mw2:
			state.fans = state.fanCutout[1] ? Fans::off : Fans::mw2;
			break;
		}
	}
	if (state.fans == Fans::series && dt > 0.0)
	{
		state.seriesElapsed += dt;
		if (state.seriesElapsed >= seriesTime)
		{
			state.seriesElapsed = 0.0;
			state.fans = Fans::parallel;
		}
	}
}

bool Switchgear::SetGroups(bool const close, bool const permitted)
{
	auto const eligible{availableGroups()};
	if (close && (state.selector != 0 || !permitted || state.nul || (!eligible[0] && !eligible[1])))
	{
		return false;
	}
	state.sg = close ? eligible : std::array<bool, 2>{};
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
		return state.sg;
	}
	// NK programme, notes 11 and 15. P1 and T2 select the same pair.
	auto const firstAtA{state.selector == 4 || state.selector == -3};
	auto const first{firstAtA == (cab > 0)};
	return {first && state.sg[0], !first && state.sg[1]};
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
		SetGroups(false, false);
		UpdateFans(0.0, false, false, false);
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
	if (saved.armed != (saved.sg[0] || saved.sg[1]) || !(saved.seriesElapsed >= 0.0 && saved.seriesElapsed < seriesTime) ||
	    (saved.fans != Fans::series && saved.seriesElapsed != 0.0) ||
	    (!config.motorBlowers && (saved.fans != Fans::off || saved.paw != Paw::both || saved.fanCutout[0] || saved.fanCutout[1])))
	{
		return false;
	}
	auto candidate{*this};
	candidate.state = saved;
	auto const running{candidate.RunningFans()};
	auto const eligible{candidate.availableGroups()};
	if ((saved.paw == Paw::mw1 && running[1]) || (saved.paw == Paw::mw2 && running[0]))
	{
		return false;
	}
	for (std::size_t i = 0; i < saved.sg.size(); ++i)
	{
		if ((saved.sg[i] && !eligible[i]) || (running[i] && saved.fanCutout[i]))
		{
			return false;
		}
	}
	state = saved;
	return true;
}

} // namespace physics::em10
