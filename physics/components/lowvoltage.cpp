/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "physics/components/lowvoltage.h"

namespace physics
{
void LowVoltageSupply::UpdateCircuit()
{
	if (!HasCircuit())
		return;
	circuit.Update(batteryOn);
	batteryVoltage = circuit.Reading(LowVoltageBus::battery).voltage;
	// These historical names refer to the control and converter circuits, irrespective of nominal voltage.
	SetSupply(circuit.Reading(LowVoltageBus::control).voltage, circuit.Reading(LowVoltageBus::converter).voltage > 0);
}
} // namespace physics
