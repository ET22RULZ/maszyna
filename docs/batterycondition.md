# Initial condition and temperature of auxiliary batteries

Lead–acid and [nickel–iron](nickeliron.md) batteries accept the same
`BatteryStart` input. The existing `Initialize(soc)` overload starts a new
battery at `config.temperatureC`. With the original configuration the
temperature stays fixed and both health factors are 1.

## Starting a scenario

The following example assumes a configured pack. All numerical values for
wear, weather and heat transfer in this document are synthetic test values.

```cpp
physics::BatteryStart start;
start.scenarioSeed = 42;
start.vehicleId = "EU07-001";
start.soc = {0.6, 0.9};
start.capacitySOH = {0.7, 1.0};
start.resistanceSOH = {1.0, 1.8};
start.ambientC = -10;
battery.config.thermal = {75000, 5, 0.003};
battery.config.resistanceTemperatureSlope = 0.015;
if (!battery.Initialize(start))
    return false;
```

Equal range endpoints fix a parameter. Otherwise the model makes independent
uniform draws using a scenario seed and a stable vehicle ID. Supply a distinct
ID per battery when a vehicle has several sets. Initialization order and
changes to other ranges do not affect a draw. The ID must remain valid until
`Initialize` returns. A nonzero `sectionSocSpread` adds a uniform deviation
between minus and plus that amount to each section's initial SoC, clamped
to [0, 1]. For example, 0.04 means up to four percentage points. The Pb model
can have multiple sections. The NiFe model has one.

The caller supplies the ambient temperature from the weather. Set
`initialTemperatureC` to override the initial pack temperature, for example
when leaving a heated shed. During operation call `SetAmbientTemperature`
when weather changes and keep passing idle steps to `Update`. Only `Update`
advances the thermal state. `Condition()` exposes temperature and wear.
`TakeSnapshot()` saves the actual draws, section charges, ambient and pack
temperature and electrical state. Use `RestoreSnapshot()` on a pack of the
same configuration to resume. No scenario RNG or vehicle ID is needed to
restore it. These are component APIs. Connection to weather, vehicle data,
the auxiliary circuit and scenario save files is a later integration step.

## Charge, resistance and heat

- The aged capacity of a section is its rated Ah multiplied by `capacitySOH`.
  SoC is relative to that aged capacity. The health factors stay fixed during
  a scenario. There is no cycle counting or calendar degradation.
- `RemainingCapacityAh` counts stored charge. Below 20 °C the temporarily
  inaccessible fraction of aged capacity is
  `clamp((20 - T) * coldCapacitySlope, 0, 1)`. `UsableCapacityAh` and discharge
  limits account for that amount. Warming recovers access to the charge.
  An empty or cold pack can still accept charge within its electrical limits.
- Both ohmic and polarization resistances scale by
  `resistanceSOH * exp(resistanceTemperatureSlope * (20 - T))`.
  A factor of 1.5 represents 50% higher resistance. NiFe leakage also
  follows temperature. Electrical coefficients use the temperature at
  the start of each physics step. Use short steps when temperature changes.
- The pack has one thermal mass shared by all sections. Its heat balance is
  `C dT/dt = sum(I² R₀ + sum(Vrc² / Rrc)) - K (T - Tambient)`.
  Here C is `heatCapacity` in J/K and K is `conductance` in W/K.
  The model uses actual branch currents, weights RC losses by the remaining
  cooling time and splits interrupted pulses into loaded and idle intervals.
  It omits separate reaction and gassing heat. Zero heat capacity and zero
  conductance together keep the pack at its initial temperature.

## Example with a 12 A load

Use the 72-cell NiFe test profile at 80% SoC, the thermal coefficients above,
constant ambient temperature and 600 steps of one second. A worn pack has
80% capacity and 1.5 times the new resistance in this example. The last
voltage is the loaded sample from the start of the final step.

| Ambient | Condition | Initially usable | Initial voltage | Last voltage | Final pack temperature |
| --- | --- | ---: | ---: | ---: | ---: |
| 20 °C | New | 48.00 Ah | 92.95 V | 88.20 V | 20.62 °C |
| 20 °C | Worn | 38.40 Ah | 91.55 V | 84.50 V | 20.93 °C |
| −10 °C | New | 42.60 Ah | 91.36 V | 84.02 V | −9.03 °C |
| −10 °C | Worn | 34.08 Ah | 89.15 V | 78.29 V | −8.55 °C |
