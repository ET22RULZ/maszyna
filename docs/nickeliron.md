# Nickel–iron auxiliary battery

Use `physics::AuxiliaryBatteryFor<physics::StorageTechnology::nickelIron>` for one
fixed string of identical cells. The default `AuxiliaryBattery` still selects
lead–acid. The [unit test](../tests/unit/test_nickelironbattery.cpp) provides an
example configuration. No vehicle selects this profile yet.

## Electrical interface

Set the configuration before calling `Initialize(initialSoc)`. Use one section
for discharge or charging, and zero sections for isolation. Positive current
discharges the string. Negative current charges it. Time is in seconds.
`Evaluate` runs a trial without advancing the state. Call `Update` once for the
accepted step, including during isolation.

Each cell has a piecewise linear open-circuit voltage and a series resistance.
Two RC branches retain signed polarization voltages when the current changes
direction. At rest both decay with the discharge time constants. For current
I the pack voltage is N × (OCV − I R₀ − Vfast − Vslow).

Charging efficiency varies linearly with state of charge. The model integrates
charge, leakage and RC voltages for constant current over the step. The energy
counters integrate terminal power across the segments of the OCV curve.
`Result::point` samples the start of the pulse. `appliedTime` reports its
duration before a limit interrupts it. The remaining time elapses at zero
current. Voltage bounds combine the extrema of each component separately,
so they can be conservative immediately after current reversal.

The auxiliary circuit owns any latching relay. Cell voltage, charge and
current limits still apply. A depleted string can accept charge immediately.
The C5 calibration keeps temperature fixed. Both chemistries support
[optional initial wear and thermal dynamics](batterycondition.md).
The string still omits individual cell imbalance, the charger regulator
and vehicle wiring.

## EU07 reference case

[EU06/EU07, section 7.29, printed page 253](https://www.zzmgliwice.pl/files/lok_serii_eu06_eu07_cz2.pdf#page=40)
describes 72 NiFe cells in 24 boxes, 60 Ah at a five-hour discharge, 12 A
discharge current and 10 A or 15 A charging current. The discharge targets
are 1.2 V mean and 1.0 V final per cell. The stated charging range is 1.4–1.8 V
per cell.

The test uses the following estimates at 20 °C. These parameters need validation
against voltage and current traces from the historical battery.

| Quantity | Test value |
| --- | --- |
| Open-circuit voltage at 0, 5, 20, 50, 80 and 100% | 1.105, 1.230, 1.280, 1.318, 1.330 and 1.385 V per cell |
| Ohmic resistance | 3.25 mΩ per cell |
| Fast and slow branches during discharge | 2.5 mΩ, 15 s and 3 mΩ, 140 s |
| Fast and slow branches during charge | 5 mΩ, 15 s and 10.25 mΩ, 187 s |
| Coulombic efficiency | 95% when empty to 55% when full |
| Self-discharge | 1% of remaining charge per day |
| Resistance multiplier at T in °C | exp(0.015 × (20 − T)) |
| Leakage rate multiplier at T in °C | exp(0.04 × (T − 20)) |
| Discharge and charge current ceilings | 80 A and 25 A |

The two time scales and temperature dependence draw on
[experiments with a different NiFe cell](https://www.frontiersin.org/journals/energy-research/articles/10.3389/fenrg.2020.509052/full).
For comparison, a [modern NiFe data sheet](https://ww1.prweb.com/prfiles/2017/05/26/14375228/Iron_Edison_Nickel_Iron_NiFe_Battery_SPECS.pdf#page=3)
also reports daily self-discharge. The current ceilings are simulation
parameters and do not describe the locomotive's relay settings.

## Reproducing the calibration

Initialize a fully charged string at 20 °C. Apply 12 A in one-second steps
until `limitingSection` is set. Accumulate the loaded voltage weighted by
`appliedTime`. Read the final loaded sample before voltage recovery.

| Quantity | Target | Simulation |
| --- | ---: | ---: |
| Loaded time | 5 h | 4 h 59 min 41 s |
| Delivered charge | 60 Ah | 59.94 Ah |
| Mean pack voltage | 86.4 V | 86.42 V |
| Last loaded sample | 72 V | 72.00 V |
| Delivered terminal energy | 5.184 kWh from nominal values | 5.180 kWh |

Separate trials from empty at constant current give 78.21% after 6 h at
10 A and 78.24% after 4 h at 15 A. Both supply 60 Ah at the terminals.
Charging losses reduce stored charge. An ideal current source can drive the
voltage above 110 V, and the initial voltage of an empty string may fall
below 1.4 V per cell. These trials do not predict the charging time with a
regulated locomotive supply.
