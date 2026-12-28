#pragma once

#include "physics/components/auxiliarybattery.h"

namespace test
{
using Eu07Battery = physics::AuxiliaryBatteryFor<physics::StorageTechnology::nickelIron>;

// EU07 reference: 72 cells, C5 = 60 Ah, 1.2 V mean and 1.0 V end of discharge.
// Other parameters are estimates for testing, not a measured 4G 60H model. See docs/nickeliron.md.
inline Eu07Battery::Config Eu07BatteryConfig()
{
	Eu07Battery::Config c;
	c.cellCount = 72;
	c.capacityAh = 60;
	c.ocv = {{0, 1.105}, {0.05, 1.23}, {0.2, 1.28}, {0.5, 1.318}, {0.8, 1.33}, {1, 1.385}};
	c.cellOhmicResistance = 0.00325;
	c.discharge = {{0.0025, 15}, {0.003, 140}};
	c.charge = {{0.005, 15}, {0.01025, 187}};
	c.peakCurrent = 80;
	c.chargeCurrent = 25;
	c.minCellVoltage = 1;
	c.maxCellVoltage = 1.8;
	c.efficiencyEmpty = 0.95;
	c.efficiencyFull = 0.55;
	c.selfDischargePerDay = 0.01;
	c.resistanceTemperatureSlope = 0.015;
	c.leakageTemperatureSlope = 0.04;
	return c;
}

} // namespace test
