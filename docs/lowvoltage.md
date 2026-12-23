# Local low-voltage buses

A vehicle with an empty `LowVoltageSupply::Circuit()` keeps the original
battery drain, converter and train supply behaviour. Registering the first
branch selects the three-bus circuit. No existing vehicle definition enables
it. This stage provides the instantaneous linear network for use from C++.

| Bus | Measurement | Existing vehicle access |
| --- | --- | --- |
| `LowVoltageBus::battery` | Battery terminals upstream of the disconnect | `BatteryVoltage()` |
| `LowVoltageBus::control` | Control equipment supply | `Voltage24v()`, `Is24vAvailable()` |
| `LowVoltageBus::converter` | Converter output terminals | `Is110vAvailable()` |

The historical names identify circuits. They do not impose nominal voltages.
The two availability flags indicate positive bus voltage. A live output
terminal alone does not establish whether the converter is running.

## Example

The following example assumes a new supply and a manual battery switch.
All values are synthetic. Currents are in A, voltages in V and resistances
in ohms.

```cpp
using Bus = physics::LowVoltageBus;
auto &network = supply.Circuit();
auto const battery = network.AddSource(Bus::battery, 100, 0.1);
auto const cable = network.Connect(Bus::battery, Bus::control, 0.1, 25);
auto const equipment = network.AddLoad(Bus::control, 9.8);
if (!battery || !cable || !equipment)
    return false;
supply.SwitchBattery(true);
supply.UpdateCircuit();
```

With a closed switch, 10 A flows and both the source and cable drop 1 V.
The battery terminals read 99 V and the control bus reads 98 V.
Opening the switch breaks every link touching the battery bus, in either
direction. A terminal-side load remains connected. In this example the
battery returns to 100 V and the control bus falls to zero. A separate
110 V source on the converter bus with 0.1 ohm internal resistance and
a 0.1 ohm link to control restores 107.8 V at the equipment.

## Branches and protection

- Registration returns an optional index. Store the index to read `Current`,
  switch the branch with `SetEnabled`, or refresh a source using `SetSource`.
  The index stays valid as equipment is added. A rejected registration leaves
  the circuit unchanged. Resistances must be finite and positive.
- A source is a voltage behind a series resistance. Positive current flows
  into the bus and negative current flows back into the source. Disable an
  isolated source explicitly. A connected zero-volt source still conducts.
  Load current flows to the common return. Link current is positive from
  the first bus to the second.
- The optional last argument is the instantaneous fuse rating. Zero omits
  the fuse. An overload in either direction opens the affected branch.
  All overloaded fuses in one calculation open together. Recalculation
  continues until no additional fuse opens. `ReplaceFuse` is explicit and
  a persistent overload will blow the replacement on the next update.
- `Reading(bus)` gives the last settled voltage and summed currents. At
  each bus, source current equals load current plus net outgoing link
  current. A floating group without a source reads zero. Changes take
  effect at the next update.

## Integration boundary

The vehicle refreshes the network once at its battery update. The old
voltage drain and end-of-step supply assignment are bypassed for a wired
vehicle. Local control and converter voltages are visible to the coupling
code. Trainline feedback into the network and energy exchange with other
vehicles are outside this stage.

A single linear segment from a Pb or NiFe battery's `Describe` can supply
the EMF and resistance. See [the circuit tests](../tests/unit/test_lowvoltage.cpp)
for a comparison with `Evaluate`. A registered source is an instantaneous
equivalent. It does not own the battery or advance its state. Current
limits, charging, time integration and nonlinear equipment belong to the
next step. No new vehicle file entries or save fields are introduced.
