# Local low-voltage buses

A vehicle with an empty `LowVoltageSupply::Circuit()` keeps the original
battery drain, converter and train supply behaviour. Registering the first
branch selects the three-bus circuit. No existing vehicle definition enables
it. Configure the circuit in C++ before the first vehicle step.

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
if (!supply.UpdateCircuit())
    return false;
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

## Time-dependent battery and loads

Use `AddBattery` for an initialized auxiliary Pb or NiFe pack. The circuit
owns the supplied value. Passing an lvalue copies it. Use the returned
branch index with `BatteryAt` to inspect the live model. All sections of
a Pb set form a series string. Several sets can share the battery bus.
The existing `AddSource` is still a static electrical equivalent.

This example assumes an initialized pack, a manual switch and a fresh
supply. The [solver tests](../tests/unit/test_lowvoltagesolver.cpp) contain
the complete synthetic test profiles.

```cpp
using Bus = physics::LowVoltageBus;
auto &network = supply.Circuit();
auto const battery = network.AddBattery(std::move(pack));
auto const converter = network.AddSource(Bus::converter, 110, 0.1);
auto const load = network.AddCurrentLoad(Bus::control, 55, 60);
if (!battery || !converter || !load || !network.LimitSource(*converter, 40))
    return false;
if (!network.Connect(Bus::battery, Bus::control, 0.02)
    || !network.Connect(Bus::converter, Bus::control, 0.02))
    return false;
supply.SwitchBattery(true);
if (!supply.UpdateCircuit(0.01))
    return false;
```

With a 100 V battery behind 0.1 ohm, the converter delivers 40 A, the
battery supplies the other 15 A and the control bus reads 98.2 V.
`LimitSource` selects a converter that blocks reverse current and caps its
output. Its voltage can fall under overload. Its current rating is separate
from the fuse rating.

| Load | At or above knee voltage K | Below K |
| --- | --- | --- |
| `AddCurrentLoad(bus, amps, K)` | I = amps | I = amps × U / K |
| `AddPowerLoad(bus, watts, K)` | I = watts / U | I = watts × U / K² |

Both laws are continuous and produce zero current on a dead bus. The
resistive behaviour below the knee is an approximation for generic loads.
Individual devices can later implement their own dropout and restart logic.

## Solving and accounting

1. The vehicle passes elapsed simulation time to `UpdateCircuit`. A circuit
   with batteries divides long steps into intervals of at most 10 ms.
   Optional `SwitchEvent` entries specify an offset in seconds, a branch
   index and its new enabled state. Supply them in time order. Changes at
   the same offset take effect together. A change at the end of the step
   updates readings without drawing additional energy.
2. `Describe` supplies the present EMF and resistance. The network updates
   load conductance and converter operating regions until current imbalance
   on **each** bus is at most 1e-8 A. It starts at the highest source EMF.
   If necessary it retries from low voltage halfway through the iteration
   budget, which defaults to 64 per topology. An extrapolated trial always
   undergoes another current balance check.
3. `CurrentLimits` and `Evaluate` check a candidate without advancing the
   batteries. A hard pack limit opens its branch for the rest of the
   interval. A limit reached partway through splits the interval. The
   next interval tests availability again. Fuse trips also cause a new
   balance calculation before any energy is committed.
4. Each pack gets one `Update` per accepted interval, including idle time.
   Passing zero seconds settles the network without integrating charge.
   On invalid input or failure to converge the call returns false and
   preserves all previous readings, switches, fuses and pack states.
   `CircuitSettled()` exposes the result of the last supply update.
5. `LastBalance()` reports energy for the most recent accepted call in
   joules. Signed external terminal energy plus signed battery terminal
   energy equals load energy plus wire loss within numerical tolerance.
   This balance samples bus voltage at each interval start. The NiFe
   battery's own kWh counter integrates the evolving polarization and OCV
   over that interval, so the two measures converge as the step shrinks.

## Integration boundary

Wired vehicles bypass the legacy voltage drain and end-of-step supply
assignment. The coupling code sees local control and converter voltages.
Trainline feedback, converter input power, coil dynamics, vehicle file
entries and persistence of the complete network remain outside this stage.
