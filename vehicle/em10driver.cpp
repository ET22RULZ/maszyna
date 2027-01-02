/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/em10driver.h"

#include "physics/vehicle.h"
#include "vehicle/enginestart.h"

#include <cmath>

namespace em10_driver
{
namespace
{
using physics::Vehicle;

void prepareReservoir(Vehicle &loco)
{
	auto &air{loco.pantographAir};
	if (loco.EnginePowerSource.CollectorParameters.CollectorsNo == 0)
	{
		return;
	}
	// The driver attends the local cock and WDSP on each locomotive.
	// Keep the small reservoir isolated until the main pipe can take over.
	auto const supplied{loco.mainPipe.Pressure() > 4.5};
	if (!air.config.autoValve)
	{
		air.ConnectToMainReservoir(supplied);
	}
	air.SwitchCompressor(!supplied && !air.IsPressureSwitchPrimed());
}

bool groupsReady(Vehicle const &loco)
{
	auto const &gear{loco.EM10Switchgear().Status()};
	return loco.lineBreaker.IsClosed() && gear.bypass && gear.armed && loco.lineContactors.IsClosed();
}

bool auxiliariesReady(Vehicle const &loco)
{
	return (loco.converter.config.start == start_t::disabled || loco.converter.IsRunning()) &&
	       (loco.air.config.mainReservoirVolume <= 0.0 || loco.mainPipe.Pressure() > 4.5) &&
	       loco.EM10Switchgear().Status().bypass && loco.LineContactorsInterlockReleased();
}

bool closeBreaker(Vehicle &loco)
{
	if (!loco.lineBreaker.IsClosed())
	{
		if (loco.converter.IsOverloaded())
		{
			loco.ConverterSwitch(false, range_t::local);
		}
		if (loco.EM10Auxiliaries().Status().nc)
		{
			loco.CompressorSwitch(false, range_t::local);
		}
		loco.RelayReset(relay_t::primaryconverteroverload | relay_t::tractionconverteroverload | relay_t::tractionnmotoroverload, range_t::local);
		loco.MainSwitch(true, range_t::local);
	}
	return loco.lineBreaker.IsClosed();
}

bool needsDirectionForReset(Vehicle const &loco)
{
	return loco.FuseFlag || !loco.protection.GroundHolds();
}

bool select(Vehicle &lead, int const target)
{
	// Move NK by its actual detents. PBN may hold it until standstill
	// and until the current has died away.
	auto const &gear{lead.EM10Switchgear().Status()};
	while (gear.selector != target)
	{
		if (!(gear.selector < target ? lead.DirectionForward() : lead.DirectionBackward()))
		{
			return false;
		}
	}
	auto const *second{lead.EM10Partner()};
	return !second || second->EM10Switchgear().Status().selector == target;
}

void startMachines(Vehicle &lead)
{
	lead.ConverterSwitch(true);
	lead.CompressorSwitch(true);
	for (auto const side : VehicleEnds)
	{
		lead.MotorBlowersSwitchOff(false, side);
		lead.MotorBlowersSwitch(true, side);
	}
}
} // namespace

void PrepareAir(Vehicle &lead)
{
	prepareReservoir(lead);
	if (auto *second{engine_start::engine(lead, lead, 2)})
	{
		prepareReservoir(*second);
	}
}

bool GroupsReady(Vehicle const &lead)
{
	auto const *second{lead.EM10Partner()};
	return lead.CabMaster() && groupsReady(lead) && (!second || groupsReady(*second));
}

bool Prepare(Vehicle &lead, int const direction)
{
	if (!lead.CabMaster() || lead.CabActive == 0 || direction == 0)
	{
		return false;
	}
	auto *second{engine_start::engine(lead, lead, 2)};
	auto const target{direction * lead.CabActive > 0 ? 1 : -1};
	lead.DecMainCtrl(lead.MainCtrlPos());
	if (lead.DynamicBrakeRatio() > 0.0)
	{
		// During a trip, retain an existing braking order while coasting
		// to a speed at which PBN lets the driver return NK to zero.
		if (lead.Vel >= physics::em10::RheostaticBrake::cutoff)
		{
			return false;
		}
		lead.DynamicBrakeLevelSet(0.0);
	}
	if (second && lead.EM10Switchgear().Status().selector != second->EM10Switchgear().Status().selector)
	{
		// If II missed the last step, return I to the position still
		// held by II and repeat the change through the usual interlocks.
		if (!select(lead, second->EM10Switchgear().Status().selector))
		{
			return false;
		}
	}
	if (!GroupsReady(lead))
	{
		// The generic ground and motor relays require a direction to reset.
		// WS and WG both require NK back at zero afterwards.
		if (needsDirectionForReset(lead) || (second && needsDirectionForReset(*second)))
		{
			if (!select(lead, target))
			{
				return false;
			}
			lead.RelayReset(relay_t::maincircuitground | relay_t::tractionnmotoroverload);
		}
		if (!select(lead, 0) || !closeBreaker(lead) || (second && !closeBreaker(*second)))
		{
			return false;
		}
	}
	startMachines(lead);
	if (!auxiliariesReady(lead) || (second && !auxiliariesReady(*second)))
	{
		return false;
	}
	if (!GroupsReady(lead))
	{
		lead.SetEM10GroupContactors(true);
	}
	return GroupsReady(lead) && select(lead, target);
}

bool IncreasePower(Vehicle &lead)
{
	auto const &gear{lead.EM10Switchgear().Status()};
	auto const *second{lead.EM10Partner()};
	if (!GroupsReady(lead) || std::abs(gear.selector) != 1 || lead.protection.PressureSwitchTripped() ||
	    (second && (second->EM10Switchgear().Status().selector != gear.selector || second->protection.PressureSwitchTripped())))
	{
		return false;
	}
	return lead.IncMainCtrl(1);
}

bool IncreaseBrake(Vehicle &lead, int const vehicles)
{
	// With wagons leave the demand to the train brake and EStED.
	auto const *second{lead.EM10Partner()};
	if (vehicles != (second ? 2 : 1) || !GroupsReady(lead) || !lead.DynamicBrakeAvailable() ||
	    (second && (!second->DynamicBrakeAvailable() || second->EM10Switchgear().Status().selector != lead.EM10Switchgear().Status().selector)))
	{
		return false;
	}
	lead.DecMainCtrl(lead.MainCtrlPos());
	// 0H orders no force. The first brake request must reach H1.
	return lead.IncDynamicBrakeLevel(lead.DynamicBrakeRatio() == 0.0 ? 2 : 1);
}

bool DecreaseBrake(Vehicle &lead)
{
	// Return directly from H1 to neutral so NJH can take power again.
	return lead.DecDynamicBrakeLevel(lead.DynamicBrakeRatio() <= 2.0 / physics::em10::RheostaticBrake::positions ? 2 : 1);
}
} // namespace em10_driver
