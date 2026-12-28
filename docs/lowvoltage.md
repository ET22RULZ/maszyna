# Local low-voltage buses

A vehicle with an empty `LowVoltageSupply::Circuit()` and no jumpers keeps the original
battery drain, converter and train supply behaviour. Registering the first
branch or train wire selects the network solver. Use the optional
[LowVoltage table](#stage-15-vehicle-definitions) in the vehicle definition
or configure the circuit in C++ before the first vehicle step.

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
- The optional last argument is the fuse rating in A. Zero omits
  the fuse. The default action is instantaneous in either direction.
  Use `SetFuseI2t` for a thermal element (stage 12).
  All instantaneous overloads in one calculation open together. Recalculation
  continues until no additional fuse opens. `ReplaceFuse` is explicit and
  a persistent overload will blow the replacement on the next update.
- `Reading(bus)` gives the last settled voltage and summed currents. At
  each bus, source current equals load current plus net outgoing link
  current. A floating group without a source reads zero. Changes take
  effect at the next update.

## Time-dependent battery and loads

Use `AddBattery` for an initialized auxiliary Pb, NiFe or NiCd pack. The circuit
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
   with batteries, coils, bulbs or rotating machines normally divides long steps
   into intervals of at most 10 ms. See stage 14 for the isolated bank case.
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
3. `Evaluate` checks the requested pulse against the current, voltage and
   capacity limits of each section without advancing the batteries. A hard pack limit opens its branch for the rest of the
   interval. A limit reached partway through splits the interval. The
   next interval tests availability again. Instantaneous fuse trips also cause a new
   balance calculation before any energy is committed. A thermal fuse
   splits the step at melting and only carries current up to that point.
4. Each pack gets one `Update` per accepted interval, including idle time.
   Passing zero seconds settles the network without integrating charge.
   On invalid input or failure to converge the call returns false and
   preserves all previous readings, switches, fuses and pack states.
   `CircuitSettled()` exposes the result of the last supply update.
5. `LastBalance()` reports energy for the most recent accepted call in
   joules. Signed external terminal energy plus signed battery terminal
   energy equals load energy plus wire and charger losses and net exported
   energy within numerical tolerance.
   This balance samples bus voltage at each interval start. The NiFe
   battery's own kWh counter integrates the evolving polarization and OCV
   over that interval, so the two measures converge as the step shrinks.

## Windings and contact positions

Register one `AddContactor` branch per independently fed winding. A relay,
contactor, valve or breaker holding magnet can use the same DC model.
Separate holding and valve windings each consume current. Multiple poles on
the same armature share one winding. `AddContact` connects two local buses
through a normally open or normally closed pole with the specified wire
resistance plus the configured contact resistance. These poles are optional.
An observed traction contactor needs only its winding.

The winding follows `L dI/dt = U - R I` at the solved bus voltage. Nominal
voltage identifies the rating. By default current must continuously exceed the
pickup threshold or fall below the dropout threshold for the corresponding
mechanical delay. Both delays are positive. Closure inserts the optional
series economizer. Loss of feed ends bus draw immediately. Residual winding
current decays through the model resistance, without arc or flyback voltage
simulation.

During each interval of up to 10 ms the solver balances the mean winding
current from the exponential solution. It shortens and re-solves the
interval at the first contact change or timed phase boundary. All windings
advance together. A failed solve rolls back the full step including the
phase timer. The diagnostic panel lists each winding by schematic name
(or branch index), command, instantaneous winding current, armature and
fuse. `Current(id)` gives the last interval's mean bus current.
`ContactorAt(id).Current()` and `.Closed()` report the end state.

### Position table and directional transitions

This example uses synthetic windings and timings. Each row or phase lists
the **complete** set of commanded windings. Here K stays energized while
A releases. After A opens and the controller reaches 40% of its switching
interval, B and C receive power together. Both must close and the controller
must reach 80% before the final command adds D.

```cpp
using Circuit = physics::LowVoltageCircuit;
using Bus = physics::LowVoltageBus;
auto &net = supply.Circuit(); // already wired to a control supply
auto addCoil = [&net](char const *name) {
    physics::Contactor::Config c{110, 110, 2.2, 0.7, 0.2, 0.05, 0.03, 110, 0.001, name};
    c.startingContactor = true;
    return net.AddContactor(Bus::control, c).value();
};
auto const k = addCoil("K");
auto const a = addCoil("A");
auto const b = addCoil("B");
auto const c = addCoil("C");
auto const d = addCoil("D");
Circuit::Program table;
table.rows = {
    {{0, 0}, {}},
    {{7, 0}, {k, a}},
    {{8, 0}, {k, b, c, d}}
};
table.transitions = {
    {{7, 0}, {8, 0}, {
        {{k},       {},     {a}, 0.4},
        {{k, b, c}, {b, c}, {},  0.8}
    }},
    {{8, 0}, {7, 0}, {
        {{k}, {}, {b, c, d}, 0.4}
    }}
};
if (!net.SetProgram(table))
    return false;
```

A position is the pair of actual main and field steps. The vehicle reads
the field step from `RList` when the traction calculation does. Standalone
tests call `RequestPosition({8, 0}, 0.1)` before `Update`. Phase fields in
order are commands, required closed armatures, required open armatures
and an absolute end fraction in the range 0 to 1. Fractions must be
nondecreasing. Zero makes a phase depend solely on the contact checks.

The observed position change starts the clock. The existing `.fiz` keys
in `Cntrl.` supply the times in seconds. Direction refers to controller
movement. In one upward step some contacts can open while others close.

| Movement | Vehicle setting | Interval in the 4E fixture | 40% phase boundary |
| --- | --- | --- | --- |
| Up | `SCDelay` (`CtrlDelay`) | 260 ms | 104 ms |
| Down | `SCDDelay` (`CtrlDownDelay`) | 50 ms | 20 ms |
| Down with `SCDDelay` omitted | `SCDelay` | 260 ms | 104 ms |

The ET22 group change uses four times `SCDelay`. `IniCDelay` still
controls the initial line contactor delay.

Set `Config::startingContactor` for starting contactors in the program.
When a command changes, the winding current starts rising or decaying
immediately. All starting contacts commanded together share the phase
deadline. The final row uses the end of the controller interval. With
no explicit phases, the contacts have the full interval. A 100 ms
step with commands issued at 40 ms leaves 60 ms for the final row.
Current rise or decay and armature travel are included in those 60 ms.
A held command keeps its current and any existing deadline.

At the deadline each armature switches only if its own current meets
the pickup or dropout threshold. If it misses, normal current thresholds
and mechanical delays govern subsequent movement. The same fallback
applies when a command arrives after its deadline, a phase has no timing
or the controller interval is zero. An interlock can therefore delay a
command past the end of the step. Other devices keep their independent
mechanical delays throughout.

A new actual position replaces the previous schedule without queuing
notches. A pending contact interlock still holds the existing commands
until the feedback matches. The observer then follows the latest transition.
A missing transition applies the row directly once interlocks permit.
A failed pickup can hold the LV program indefinitely while the traction
controller continues. Zero cancels the interlock and removes programmed
commands immediately. Starting contacts use the descent interval for
release. A missing row removes commands using independent delays and sets
`PositionKnown()` false. Auxiliary branches outside the command sets remain
independent and can use `SetEnabled` or timed events.

`ObservedPosition()` follows the controller. `AppliedPosition()` is the last
row reached by the program. `Synchronized()` requires a known row, no
pending phase and matching armatures on all programmed coils. The observer never writes the traction
controller, PSR, line contactors, motor connections or starting resistance.

### EPA42 example from figure 2

| Actual notch | SO contacts closed | SO contacts open |
| --- | --- | --- |
| 4 | SO1 through SO6 | SO7 and SO8 |
| 5 | SO7 and SO8 | SO1 through SO6 |

The EPA42 test covers these eight states. It assumes one normally open
pole per synthetic winding. Figure 2 specifies steady contact positions.
It does not establish the grouping of drive mechanisms, winding ratings
or switching delays. The example above is independent of that diagram.

## Rotary motor-generator

A vehicle can register several motor-generators on the converter bus. Without
registration the existing converter logic and vehicle definitions are unchanged.
The following test parameters are illustrative. They are not measurements of
a particular locomotive.

```cpp
using Bus = physics::LowVoltageBus;
auto &net = supply.Circuit();
physics::RotaryConverter::Config set;
set.inertia = 1.2;               // kg m^2 for both rotors
set.drag = 0.03;                 // Nm per rad/s
set.motorConstant = 18;          // V per rad/s, also Nm/A
set.motorResistance = 60;        // ohms including series resistance
set.generatorConstant = 0.95;    // full field, V per rad/s
set.generatorResistance = 0.09;  // ohms
set.regulatedVoltage = 110;      // V
set.currentLimit = 80;           // A for the entire generator
set.fieldTime = 0.25;            // s from zero to full field at full error
set.fieldDecay = 3;              // s after loss of drive
auto const generator = net.AddRotaryConverter(set);
auto const load = net.AddLoad(Bus::converter, 2.2);
if (!generator || !load || !net.SetRotarySupply(3000) || !supply.UpdateCircuit(3))
    return false;
```

Standalone tests set the motor voltage directly. In a vehicle the existing
converter switch, delay, breaker and overload logic authorize the motor.
The vehicle supplies the actual high-voltage line voltage each step. The
average motor input current joins `TotalCurrent` once. The motor does not
regenerate into a sagging line. This connection excludes a selected diesel
genset and the separate traction battery.

The motor has constant flux and quasi-steady armature current. The core
solves the shared shaft and the generator terminal current together.
At midpoint speed w, field fraction f and generator current Ig,

- `Im = max(0, (Uin - km*w) / Rm)`
- `J*(w1 - w0)/dt = km*Im - kg*f*Ig - B*w`
- `Eg = kg*f*w`

Eliminating speed gives an equivalent voltage source and resistance for
the bus solver. The extra resistance represents the effect of load torque
on speed. Only winding resistance contributes to generator copper loss.
The integral regulator changes excitation from terminal voltage error and
saturates at zero and full field. The forward current limiter dissipates
the excess voltage drop. The model omits separate field winding power,
magnetic saturation curves and switching of starting resistors.

`SetRotarySupply(0)` cuts motor power. Field and speed decay while the
output can still feed loads. Below 1 microvolt of unpowered EMF the residual
field is cleared so a numerical tail cannot keep the bus live.
`SetEnabled(*generator, false)` opens only the output. A tripped output fuse
also leaves the shaft free to turn. Reverse current is blocked by default.
With `allowReverse = true` a connected battery can drive the generator as
a motor. Use the charging circuit below to provide the isolating contact
and reverse-current protection.

### Measurements and energy

`Rotary()->Speed()` returns rad/s, `Field()` the excitation fraction and
`Emf()` the internal open-circuit voltage at the end of the step.
`Reading(Bus::converter).voltage` and `Current(*generator)` report the last
accepted interval. The debug panel shows shaft rpm, excitation, bus voltage
and the combined source current on that bus. A positive output current
supplies the bus. A negative one takes energy from it.

`LastBalance().rotary` reports the drive input, signed output, changes in
kinetic energy and losses for the entire call, in joules. The output is
already included in `sourceJ`. The two sides of the balance satisfy

`inputJ = outputJ + kineticChangeJ + motorCopperJ + generatorCopperJ + dragJ + limiterJ`.

`Rotary()->TakeSnapshot()` and `RestoreRotary()` preserve shaft speed and
field for a circuit with the same configuration. A rejected network step
leaves motion, excitation and energy counters unchanged.

## Battery charger and reverse-current protection

`AddCharger` installs the feeder from the selected converter to control and
a fused cable from control to the battery. Use it once on a fresh circuit.
Separate direct links across those buses would bypass the protection.
The main battery switch breaks the cable. Equipment on control can still
run from a converter or a plugged-in external supply.

The example uses the EU06/EU07 design thresholds of 103 V and 12 A and
a 60 A fuse rating. The generator model, resistances, winding parameters,
15 ms relay delay and optional 20 A regulator are synthetic test values.
The delay and charge cap default to zero. Set the cap within the pack's
charge acceptance range when fitting a regulator.

```cpp
using Circuit = physics::LowVoltageCircuit;
auto &net = supply.Circuit();
auto const battery = net.AddBattery(std::move(pack));
auto const generator = net.AddRotaryConverter(
    {1.2, 0.03, 18, 60, 0.95, 0.09, 110, 80, 0.25, 3, true});
Circuit::ChargerConfig config;
config.feederOhms = 0.1;
config.cableOhms = 0.1;
config.tripDelay = 0.015;
config.chargeAmps = 20;
config.bac = {110, 110, 2.2, 0.7, 0.2, 0.05, 0.03, 110, 0.001, "BAC"};
if (!battery || !generator || !net.AddCharger(*generator, config))
    return false;
supply.SwitchBattery(true);
if (!net.SetRotarySupply(3000) || !supply.UpdateCircuit(4))
    return false;
```

Choose one value for `config.isolation`.

- `reverseCurrentRelay` (default) requires a reversible generator.
  Above `pickupVolts` on the isolated converter bus the BAC winding
  starts drawing current. Pickup requires both the current threshold and
  the mechanical closing time. The closed pole stays connected during
  rundown. BR measures current into the selected generator. A continuous
  reverse current above `reverseAmps` for `tripDelay` seconds removes
  winding power. Current can still flow until the magnetic field decays
  and BAC opens. The isolated bus must return to or below pickup voltage
  or lose its source before another pickup. `SetReverseRelayFailed(true)`
  suppresses BR operation. The winding and fuse continue to operate.
- `diode` requires a positive `diodeDrop` in volts. Forward current is
  `max(0, (Uconverter - Ucontrol - diodeDrop) / feederOhms)`.
- `electronic` combines ideal reverse blocking with a required positive
  `chargeAmps` setting. Both one-way options omit the BAC winding.

A positive `chargeAmps` caps only current flowing **into** the battery
cable. Loads can use the rest of the generator rating. The cable can
supply loads above the charging limit during discharge. The model
dissipates surplus voltage in a series regulator. It records that loss
and diode loss in `chargerJ`. Contact and cable losses remain in `wireJ`.
The two battery fuses carry the same series current in this common-return
model. A single 60 A cutout represents both poles. Thermal protection
can be configured on `Charging()->cable`. The failed pole is unspecified.

`SelectConverter(id)` selects exactly one output on the converter bus.
With BAC closed, disable the old output with `SetEnabled`, advance the
circuit until BAC opens, then select the replacement. Each source can
be a separate rotary machine. With no selector, outputs can run in parallel.
An external charger from `AddExternalCharger(volts, ohms, amps)` starts
unplugged. Enable its branch with `SetEnabled` to feed control directly
through a current-limited, reverse-blocking output.

`Charging()` exposes the selected converter, feeder, cable and optional
BAC winding indices, BR fault, trip and elapsed time. Positive feeder
current supplies control. Positive cable current charges the battery,
opposite to the pack's positive discharge convention. The debug panel
shows generator and cable currents, fuse, BR and actual BAC state.
The [charging tests](../tests/unit/test_lowvoltagesolver.cpp) exercise
rundown, restart, fault injection, external supply and switching.

## Pantograph compressor and valves

`AddAuxiliaryCompressor` puts a DC armature and a separate contactor
winding on the control bus. The example uses a synthetic 100 V test
supply. The winding, motor, tank, fuse and valve data are test parameters,
not a measured 4E equipment specification.

```cpp
using Circuit = physics::LowVoltageCircuit;
using Valve = Circuit::PantographValve;
auto &net = supply.Circuit(); // already wired to a battery and control bus
Circuit::CompressorConfig pump;
pump.contactor = {100, 100, 2, 0.7, 0.2, 0.05, 0.03, 0, 0.001, "Pump"};
pump.resistance = 1.8;
pump.motorConstant = 0.4;
pump.inertia = 0.05;
pump.friction = 1;
pump.displacement = 0.00004;
pump.efficiency = 0.6;
pump.reservoir = 0.1;
pump.fuseAmps = 60;
if (!net.AddAuxiliaryCompressor(pump))
    return false;
physics::Contactor::Config valve{100, 100, 2, 0.7, 0.2, 0.05, 0.03};
if (!net.AddPantographValve(Valve::common, valve)
    || !net.AddPantographValve(Valve::front, valve)
    || !net.AddPantographValve(Valve::rear, valve))
    return false;
```

The vehicle supplies the compressor request, tank pressure, maximum
pressure and three-way cock position to `SetCompressorSupply`.
For a standalone bench call `net.SetCompressorSupply(true, 0, 6)` once
before stepping an empty, isolated tank. Subsequent calls replace the
input pressure. Read `Compressor()->pressure` in gauge bar,
`speed` in rad/s and `flow` in free-air m³/s. The `motor` and
`contactor` indices allow separate current measurements. The debug
panel displays rpm, armature current, L/s, pressure and cutout states.

The motor circuit closes only when the contactor picks up. The winding
can release on a sag and pick up again while the request persists.
The motor fuse defaults to instantaneous action and needs
`ReplaceFuse`. The branch current is limited by the actual bus
voltage, resistance and back EMF. The model omits armature inductance
and reverse power from a coasting motor.

- `I = max(0, (U - k ω) / R)` with closed contacts, otherwise zero.
  R includes the lead and closed-contact resistances in ohms.
- `J dω/dt = k I - Tf - 100000 D ln(1 + p) / η`. The motor
  constant k uses SI units, J is in kg m² and friction Tf in Nm.
  D is the free-air displacement in m³ per motor radian including
  gearing. The gas model assumes isothermal compression from one bar
  absolute with efficiency η. A check valve prevents reverse rotation.
- `Q = D ω`. Integrated free air divided by tank volume in m³ gives
  the pressure increment in bar. The shaft can keep delivering after
  cutout. A stalled motor draws current with zero delivery.
  The solver limits each speed step to 10 ms and a quarter of
  `J R / k²`. It updates the motor and tank only on accepted intervals.

An isolated tank uses the calculated delivery and the existing leak
rate while stationary. With the main reservoir connected, its pressure
sets the tank pressure up to the vehicle limit. The auxiliary compressor
cannot fill the main reservoir. The existing gauge and pressure switch
consume the resulting tank state once per vehicle step. The governor
defaults to 4.8 bar cutout and 4.2 bar reset. The separate 4.6 bar
safety-switch priming threshold uses the highest powered pressure in
the step so a subsequent leak cannot hide the crossing.

Register only the fitted spring-return solenoids. Each registered
valve has its own current and armature travel. A short command can
remain latched while the valve moves. The common and individual
valves must both be open for that pantograph to be active.
Unregistered valves retain their existing switching logic. Vehicles
without a registered motor keep the original pump and leakage model.

## Lighting and other low-voltage loads

Create a branch on the bus that actually supplies the device, then
connect it to a vehicle signal with `LowVoltageSupply::Wire`. The branch
starts off when wired. Each signal and branch can be assigned only once.
Unwired appliances retain their original control logic. Avoid counting a
device twice by including it in a fixed background load as well.

This example assumes a control bus already connected to the battery.
The ratings below are synthetic.

```cpp
using Device = physics::LowVoltageSupply::Device;
using Bus = physics::LowVoltageBus;
auto &net = supply.Circuit();
auto const bulb = net.AddBulb(Bus::control, {100, 100, 0.1, 0.04});
auto const led = net.AddPowerLoad(Bus::control, 40, 75);
auto const heater = net.AddLoad(Bus::control, 25);
auto const wiper = net.AddMotor(Bus::control, {100, 5, 0.5, 0.004, 0.5});
if (!bulb || !led || !heater || !wiper)
    return false;
if (!supply.Wire(Device::frontLight, *bulb, light::headlight_left)
    || !supply.Wire(Device::frontLight, *led, light::headlight_right)
    || !supply.Wire(Device::windowHeat, *heater)
    || !supply.Wire(Device::wipers, *wiper))
    return false;
supply.SwitchWindowHeat(true);
```

### Filaments, LEDs and motors

`AddBulb` takes rated volts, rated watts, cold/hot resistance ratio,
thermal time in seconds and an optional brightness exponent (default 3.4).
At rated temperature the resistance is Un²/Pn. Normalized temperature
rise x approaches sqrt(U/Un) with first-order thermal lag. Resistance
interpolates between the cold and rated values using x. The optical
output is x raised to twice the exponent. Steady brightness is thus
(U/Un)^3.4. This approximation gives a cold current surge, gradual
warm-up and residual glow after disconnect. It omits filament failure
and colour shifts. Size the fuse for the cold surge or specify its melting integral.

For an LED use `AddPowerLoad` with the driver's rated input watts and
lower regulation voltage. Relative output is delivered power divided by
rated power. Below the knee it falls with the square of voltage, with
zero light and current at zero voltage. A heater uses `AddLoad` in ohms.

`AddMotor` takes rated volts, armature resistance, motor constant in SI
units, shaft inertia in kg m² and a constant opposing torque in Nm.
The solver uses the same non-regenerating armature law as the compressor.
The shaft coasts with the supply disconnected and cannot rotate backwards.
`Output(id)` returns speed relative to rated loaded speed for motors and
relative brightness for lamps. `Current(id)` always reports bus current
in A. The solver advances temperature and speed only on accepted intervals.

### Vehicle signals

| Device | Electrical model and command |
| --- | --- |
| `frontLight`, `rearLight` | Bulb or regulated lamp for one `light::` flag. Reflective end boards are excluded. |
| `compartment`, `cab`, `instruments` | Bulb or regulated lamp. Cab channels 0, 1 and 2 correspond to the machinery space and cabs A and B. Local switches follow the cab controls. |
| `shpLamp`, `vigilanceLamp` | Bulb or regulated indicator driven by its warning request. The cab retains its flash timing. |
| `windowHeat` | Resistive load controlled by `SwitchWindowHeat` in C++. |
| `hasler` | Hasler backlight only. Wire a bulb or regulated lamp switched with the instruments. Exclude its wattage from the aggregate instrument load. Speed indication and ticking follow wheel motion even without LV power. |
| `wipers` | One equivalent DC drive for electric arms, including the park return and interval pauses. Pneumatic arms do not load this branch. |
| `radioIdle`, `radioReceive`, `radioTransmit` | Base consumption with the radio and its fuse on, plus separate incremental receive or transmit loads. The cab uses audible radio messages and call or radio-stop buttons. Tests can use `SetRadioMode`. |
| `security`, `securityAlarm` | Combined SHP and vigilance standby load for the active cab, plus alarm or brake actuation. |
| `etcs` | Regulated power on an ETCS-equipped vehicle. |
| `doors` | One aggregate load while a powered door or retractable step moves. |

The cab uses one shared instrument light model. It follows the instrument
branch when wired, otherwise the Hasler lamp if that is the only one wired.

Radio, safety and door loads measure demand without overriding the
existing control and protection systems. Cab and compartment levels and
the projected left, upper and right beams use continuous brightness.
Two-state model parts use an illumination threshold. The dimmer continues
to scale the displayed light, without a separate ballast circuit.

## Integration boundary

Wired vehicles bypass the legacy voltage drain and end-of-step supply
assignment. The coupling code sees local control and converter voltages.
Stage 13 adds bidirectional train wires. Vehicle file entries and persistence
of the complete network remain outside this stage.

## Stage 11. Cab instruments and diagnostics

For a vehicle with a local circuit, `LowVoltageSupply::Meters()` holds
one sample from the last successful network step. The cab, driver debug
panel, Python screens, ZeroMQ and CSV use that sample. A rejected step
keeps the previous numbers, clears `aux_valid` and sets `aux_fault`.
Check validity before using a sample. Reading the instruments never
advances the network.

### Instrument connections

These optional cab labels use the existing gauge and indicator syntax.
The units are the values before the animation's scaling. Give the
battery ammeter a centre zero and allow negative travel for charging.

| Cab label | Python and ZeroMQ channel | Measurement |
| --- | --- | --- |
| `auxbatteryvoltage:` | `aux_battery_voltage` | V on the battery bus, before the main disconnect |
| `auxbatterycurrent:` | `aux_battery_current` | A through the battery branches, positive for discharge, negative for charging |
| `auxbusvoltage:` | `aux_bus_voltage` | V at the control bus, after cable losses |
| `auxloadcurrent:` | `aux_load_current` | A drawn by all local loads, including coils, excluding transfers between buses and charging |
| `convertervoltage:` | `converter_voltage` | V on the converter output bus |
| `convertercurrent:` | `converter_current` | A from the selected generator, or total source current on that bus without a selector. Negative under reverse current |
| `converterrpm:` | `converter_rpm` | Motor-generator shaft speed in rpm |
| `converterfieldcurrent:` | `converter_field_current` | Calibrated excitation in A |
| `converterinputcurrent:` | `converter_input_current` | A at the drive motor in the last solved interval |
| `i-auxcharging:` | `aux_battery_charging` | Net current into the bank above the numerical tolerance of 10 nA |
| `i-auxconnected:` | `aux_battery_connected` | An enabled pack with an intact fuse and a conducting path from the battery bus |
| `i-reversecurrent:` | `reverse_current_relay` | BR has tripped |
| `i-batterycontactor:` | `battery_contactor` | BAC armature closed, including its release delay |
| `i-auxfault:` | `aux_fault` | Active fault, blown fuse, battery limit, BR trip or rejected network step |

With the circuit installed, the existing `lvoltage:` and the existing
`lv_voltage` output (including UART) follow the control bus. The battery
can still show voltage with the disconnect open and the control bus dead.
Vehicles without a circuit retain the old behaviour, dictionary and log
files. The UART packet layout is unchanged.

### Reading the results

Use the channel names above as Python dictionary keys or in a ZeroMQ
`REG_SOPI` request. ZeroMQ sends floats, including 0 or 1 for booleans.
The additional channels are as follows.

| Channel | Meaning |
| --- | --- |
| `aux_battery_soc`, `aux_battery_soh` | State of charge and capacity health in percent |
| `aux_battery_capacity`, `aux_battery_temperature` | Remaining Ah and battery temperature in °C |
| `aux_battery_protection` | 0 normal, 1 pack blocked at its operating limit, 2 pack or charger cable fuse open |
| `aux_fuse_blown`, `reverse_current_relay_failed` | Any local fuse open, BR failure injected |
| `converter_field_percent`, `converter_field_calibrated` | Excitation in percent and availability of its ampere scale |
| `aux_valid` | A successful circuit sample is available for this step |

The bank includes all registered battery strings. Remaining Ah and signed
terminal currents add. SOC is weighted by present capacity, SOH and
temperature by rated Ah. A terminal load can draw current while the main
disconnect is open. The debug panel shows battery current separately from
the charger cable current, whose positive direction is **towards** the battery.

The rotary model regulates a fraction of full excitation. Set
`RotaryConverter::Config::fullFieldAmps` to the rated full-field current
to convert that fraction linearly to amperes. This scales the indication
only. With zero (default), CSV leaves the field-current cell empty,
the panel shows a percentage and numeric interfaces return zero with
`converter_field_calibrated` false.

### Recording

Enable `physicslog.trains yes` or `physicslog yes` in the simulator settings.
Alongside each logged vehicle with a local circuit, the driver writes
`physicslog/<vehicle>.lv.csv` at the physics log cadence (nominally 50 ms).
The file uses a comma separator, decimal point and elapsed seconds.
The header in `LowVoltageMeters::csvHeader` defines the column order.
`ReverseCurrentRelay` is the trip flag and `BatteryContactor` the actual
contact state. Shorter transients may occur between log samples. Existing
`.dat` files and the black-box tape format keep their column order.

## Stage 12. Faults and protection

Set initial faults in the vehicle definition or apply damage in C++ between simulation steps. It remains in
effect until cleared. Normal switch commands, the contactor program and a
converter restart cannot clear it. An unsuccessful fault request returns
false without changing the branch. Call `UpdateCircuit` to refresh the
readings. There are no random breakdowns.

### Fault injection

Here `net` is the vehicle's `LowVoltageCircuit`. Keep the branch IDs
returned at registration. `SetFaults` replaces **all** the fault fields
of the given branch. Pass `{}` to repair that branch, or edit a copy of
`FaultsAt(id)` to change one field while retaining the others.

| Operation | Effect |
| --- | --- |
| `net.SetCellShorted(pack, true)` | Bypass one cell in the first section of a series lead-acid, NiFe or NiCd bank. The active cells determine EMF, resistance, terminal energy and heat. SOC and age are retained. Pass false to repair. |
| `net.SetFaults(pack, {.open = true})` | Break the string in both directions. Other sources can still energize its bus. |
| `net.SetFaults(link, {.extraOhms = 0.2})` | Add series resistance to a cable or contact. The extra voltage drop and Joule loss follow the actual current. |
| `net.BlowFuse(id)` | Open an installed fuse, independent of its present current. |
| `net.SetFaults(coil, {.welded = true})` | Hold an already closed armature. Linked poles, the economizer and interlocks follow that mechanical state. The winding can still de-energize. |
| `net.SetFaults(coil, {.open = true})` | Break the winding supply. Existing magnetization decays and the normal release delay applies. |
| `net.SetExcitationFault(mode)` | With a powered rotary converter, `regulatorLow` and `regulatorHigh` drive excitation towards the respective stop at the controller slew rate. `fieldLoss` allows exponential field decay while the motor runs. Use `RotaryConverter::ExcitationFault::none` to restore regulation. |
| `net.SetReverseRelayFailed(true)` | Suppress BR operation. A reversible generator can take reverse current while BAC remains closed. Pass false to restore protection. |
| `net.SetFaults(generator, {.open = true})` | Isolate one converter output. Its rotary drive loses input power and coasts. The existing vehicle fault `EquipmentFault::converter` isolates all local converter outputs independently. |
| `net.SetFaults(load, {.shortOhms = 0.4})` | Replace a switched receiver by a finite resistance to return. The fault current heats the fuse, produces no light or drive torque and is included in load energy. A hot filament cools and a spinning motor coasts. |

The cell bypass represents a terminal fault. It omits heat inside the
shorted cell and requires at least one healthy cell. A load short uses the
specified **total** fault-path resistance downstream of the switch.
Zero clears the short. The existing battery current and voltage limits
still apply. If the battery reaches a hard cutoff first, no further
current from it heats the downstream fuse during that interval.

The debug panel shows affected branch IDs, blown fuses, thermal elements
at or above 50% of melting heat and excitation faults. `aux_fault` and
the CSV fault flag also cover injected damage. A starting contactor fault
can produce a contact mismatch or hold a local interlock. It does not
change traction control or the shared `SCDelay` and `SCDDelay` intervals.

### Thermal fuse

For example, the following synthetic branch has a 10 A fuse with a
100 A²s melting integral. Use the actual fuse data for a vehicle.

```cpp
auto const lamp = net.AddBulb(physics::LowVoltageBus::control, {100, 150, 0.1, 0.04}, 10);
if (!lamp || !net.SetFuseI2t(*lamp, 100))
    return false;
```

Set the positive integral on a cold, intact fuse. For rated current
`In` and integral `K`, the cooling time constant is `tau = K / In²`.
`FuseHeat(id)` is the fraction of melting heat. For constant current
over one accepted interval the update is

```text
H(t + dt) = H(t) exp(-dt / tau) + (I / In)² (1 - exp(-dt / tau))
```

At large overloads this approaches the adiabatic I²t law. At rated
current a cold fuse approaches the threshold without opening. A cold
10 A, 100 A²s element carrying 20 A opens after about 288 ms.
Both current directions heat the element. Disconnected intact fuses cool.
The network solves again at the first melting time, including a trip
exactly at the end of a step. Rejected steps retain the previous heat.
A melted fuse stays open. `ReplaceFuse(id)` installs a cold element with
the same rating and integral. A persistent short will heat it again.
This is a single thermal time constant model without arcing or a
manufacturer-specific time-current curve.

## Stage 13. Vehicle supplies and train wires

These C++ examples use synthetic circuit parameters. Stage 15 gives the
corresponding vehicle definition syntax.

### Battery banks and cranking

The extra common-return buses are `starter`, `auxiliary`, `electronics` and
`trainLine`. Their names imply no voltage or automatic connection.
Only links touching `battery` follow the existing battery disconnect.
Use a contact or switchable link for a separate isolator.

- `AddBattery(pack)` connects a string to `battery`. Several branches on
  one bus have their own internal resistance, current, limits, fuses and
  charge. They can exchange current even with the disconnect open.
- `AddBattery(Bus::starter, pack)` connects an independent bank. The
  converter bus is reserved for selected or parallel generator outputs.
  Cab battery readings aggregate only strings on `battery`. Use
  `BatteryAt(id)`, `Current(id)` and `Reading(bus)` for the other banks.
- For a shared bank register the battery **once**. Connect
  `AddStarter(Bus::battery, armatureOhms, fuseAmps)` directly to its
  terminals, or put the starter downstream of a switched cable. Include
  only the series resistance that the network does not already represent.
  The selective diesel starter uses the last solved current for torque
  and supplies the shaft speed for the next electrical step. The branch
  includes the 2 V brush drop and the saturating field. An open fuse or
  an unpowered armature delivers no torque. A vehicle without this branch
  keeps its previous cranking model.

`NickelCadmiumBattery` and `NickelIronBattery` share the two-RC equations
described in [nickeliron.md](nickeliron.md). For the auxiliary role use
`AuxiliaryBatteryFor<StorageTechnology::nickelCadmium>`. NiCd has its own
snapshot type. Supply a NiCd OCV curve, fast and slow charge and discharge
parameters, efficiency, self-discharge, temperature data and operating
limits. The NiFe reference profile is specific to its cell.

### Sources and power balance

Parallel rotary sets share the solved output voltage. Each has its own
shaft speed, regulator, field, current limit, output switch and faults.
`SetRotarySupply(volts)` drives all sets. The overload taking a branch
ID drives one. Inspect it with `RotaryAt(id)` and inject field failures
with `SetExcitationFault(id, mode)`. The vehicle applies the switched line
voltage to all drives. A charger with a selector still selects one output.
The original speed and field channels indicate the first set. Motor input
current and energy sum all sets.

`AddSupply(output, config, fuseAmps)` models a regulated, reverse-blocking
source. Use `SetInputs` to run a standalone test. In the vehicle, the
physics supplies these values every step.

| DriveType | Input used for cut-in and regulation | Input energy |
| --- | --- | --- |
| `diesel` | Engine rpm, including alternator gearing in the thresholds | `dieselInputJ` loads the diesel governor |
| `axle` | Absolute axle rpm from speed and wheel diameter | `axleInputJ` adds rolling resistance |
| `staticConverter` | Switched high-voltage line in V | `lineInputJ` contributes to line current |
| `dcDc` | Solved voltage of a different local bus | Primary current drawn from that bus |

Output EMF rises linearly from zero at `cutIn` to `volts` at
`ratedInput`, then stays regulated. The source has series droop `ohms`
and a positive current ceiling `amps`. Efficiency is terminal output
power divided by input power. There is no idle consumption. For shaft
drives, exclude any equivalent fixed auxiliary load when calibrating
the vehicle. Static conversion from a traction pack or genset is outside
the high-voltage line model.

```cpp
using Circuit = physics::LowVoltageCircuit;
using Bus = physics::LowVoltageBus;
Circuit net;
Circuit::SupplyConfig dc{Circuit::DriveType::dcDc, 25, 0.1, 15, 0.8, 60, 85, Bus::control};
if (!net.AddSource(Bus::control, 100, 0.1) || !net.AddSupply(Bus::electronics, dc)
    || !net.AddLoad(Bus::electronics, 2.4) || !net.Update(true, 1))
    return false;
```

This delivers 24 V at 10 A. The primary draws 300 W, of which 60 W is
lost. The solver reconciles the primary conductance and secondary output
before integrating charge. `conversionLossJ` reports all conversion losses
as a diagnostic. Local DC/DC losses already enter `loadJ`. External
regulated sources enter `sourceJ` at their output terminals.

### Train wires

Set `lowVoltage.config.controlJumperOhms` and/or
`lowVoltage.config.converterJumperOhms` on each vehicle. These correspond
to the historical `power24v` and `power110v` coupling flags. A positive
value enables that wire and gives the resistance from the local bus to
one coupling, including the return. Zero leaves it unwired. A vehicle
with jumpers alone can pass current through to the next vehicle.

Both ends must refer to each other, be intact, satisfy their
`PowerCoupling` requirement and carry the wire in `PowerFlag`. Each
physical link uses the sum of the two end resistances. The last member
to enter `UpdateBatteryVoltage` completes the electrical step. Call each
member once with the same time interval and keep topology fixed during
that interval. A break takes effect on the next step. Current at each
coupler is positive outwards. The legacy voltage-sharing calculation
skips these wires.

For bench tests call `LowVoltageCircuit::UpdateConsist(units, cables, dt)`
once. Each unit contains a unique circuit pointer and battery-switch
state. Connect matching buses with a `Cable` giving both unit indices,
bus and total resistance. The battery terminal bus is local. The
simultaneous solution includes remote loads, circulating currents, cable
losses and fuse trips. The earliest event splits the step for everyone.
A rejected solve leaves all circuit states and cable readings unchanged.
`exportedJ` is signed at each local terminal. Its sum over vehicles is the
energy dissipated in the jumpers.

The [network tests](../tests/unit/test_lowvoltagesolver.cpp) include
a weak primary and a remote fuse. See also the [EN57 wiring test](../tests/unit/test_auxiliaries.cpp)
and the [ST44 cranking test](../tests/unit/test_st44.cpp).

## Stage 14. Calibration and integration tests

The [integration suite](../tests/unit/test_lowvoltage_integration.cpp) wires
the vehicles in C++. The existing vehicle definitions keep their original
behaviour. Run these commands from the build directory after building
`eu07_unit_tests` (adjust the executable path for multi-configuration builds).

```sh
tests/unit/eu07_unit_tests --test-case="LV integration:*"
tests/unit/eu07_unit_tests --no-skip --test-case="LV endurance:*"
tests/unit/eu07_unit_tests --no-skip --test-case="EPA42 route:*"
```

The first command covers nine routine tests. The other commands include
the three long electrical trials and the five existing 5 km runs with
two through six coaches. Long trials are skipped by the default runner.

### What the measurements establish

The [EU07 NiFe reference](nickeliron.md) supplies the C5 targets. Both the
cell tests and the circuit tests use [one definition](../tests/unit/eu07battery.h).
At 20 °C the circuit draws 12 A through a 40 mΩ cable with a 60 A fuse.
The test obtains loaded time from the cable loss divided by I²R, including
the final partial second. Voltage and energy are measured at the battery.

| C5 quantity | Reference | Circuit result |
| --- | ---: | ---: |
| Time | 18 000 s | 17 981.2 s |
| Delivered charge | 60 Ah | 59.9373 Ah |
| Mean voltage | 86.4 V | 86.422 V |
| Last loaded sample | 72 V | 72.0019 V |
| Energy | 5.184 kWh nominal | 5.1799 kWh |

The current calibration meets the 0.2% time and mean-voltage tolerances
and the 0.1% end-voltage tolerance. No cell parameters were retuned.
The following operating points are simulations. The resistance values,
load schedules and switching thresholds used for these trials require
vehicle measurements for a field calibration.

| Trial | Conditions | Result |
| --- | --- | --- |
| EU07 control | 12 h, 3 A, 48 Ah initially, 20 °C | 11.8497 Ah remaining, 90.0899 V on control, 3.33105 kWh delivered |
| EU07 disconnect | 24 h at fixed temperature after a 1 s pulse | No external current, 99% of the charge at disconnection retained |
| 93A at rest | 12 h, 560 W lighting, 396 Ah initially | 113.44 Ah remaining, 22.9824 V on control, 6.78656 kWh delivered |
| EU07 pickup | 200 ms under a 1.65 Ω load and a 100 Ω winding at 20 °C | 82.69 V new and 77.80 V worn, only the new bank picks up the 80 V test contactor |

The 93A trial uses the [wagon definition](../tests/unit/data/fiz/11xa_v2/93a.json)
for the 24 V system, 495 Ah capacity, wheel diameter and lighting power.
It assumes a twelve-cell lead-acid string and regulated lighting. At 20 km/h
in reverse the axle turns at about 115 rpm and the test generator EMF is
below battery voltage. At 40 km/h in either direction the generator powers
the lights and charges the battery. Those speeds depend on the assumed
generator curve.

The pickup sweep covers every 10 °C from −30 through +40 °C at 80% initial
SoC. The worn bank has 80% capacity and 1.5 times the new resistance.
A zero bus reading during overload means the model opened the battery
branch at its limit. The trial measures contactor pickup only.

### Vehicle and time-step coverage

- ET22 drives two illustrative windings together within the 260 ms up
  and 50 ms down delays read from the 201E definition.
- EN57 sends 10 A through two 50 mΩ jumpers. The end car loses power
  when the second jumper opens, and the battery stops supplying that load.
- SM42 transfers the control load to a simulated shaft generator at
  prescribed engine speeds, then back to the battery at standstill.
- EPA42 and ASF each use a separate test auxiliary bank. The trial
  verifies that stepping either circuit alone debits only its own store.
  The [ASF fixture](../tests/unit/data/asf-el16.fiz) is a test-only copy of
  [the EL 16/04 definition](https://github.com/ET22RULZ/maszyna/blob/0fca0731f48dcc9db4712d1a945b7b1802f652f6/docs/asf_v1/asf.fiz).
- The fleet trial runs 64 independent EU07 vehicle circuits through a
  28–35 s interruption. The normal converter logic resumes charging when
  power returns. Each AI power monitor reports a long interruption once.
  This exercises the AI power checks without a scenery or train movement.

The EU07 time-step trial alternates 5 s on a 3 kV line and 5 s without
line power three times. It applies the corresponding frame duration to the
vehicle's electrical update and retains the solver's internal steps. The
100 Hz row is the 10 ms reference. Negative battery energy means net charge.

| Updates/s | Line input (J) | Battery (J) | Final control (V) | Final SoC (%) |
| ---: | ---: | ---: | ---: | ---: |
| 15 | 86462.4 | −12986.0 | 95.5525 | 65.0272 |
| 30 | 86479.4 | −13005.2 | 95.5538 | 65.0272 |
| 60 | 86479.4 | −13005.2 | 95.5538 | 65.0272 |
| 100 | 86464.3 | −12989.1 | 95.5528 | 65.0272 |
| 144 | 86424.9 | −12960.6 | 95.5489 | 65.0271 |

### Solver cost

A single vehicle uses stack work arrays. Coupled vehicles use dynamically
sized arrays. Back substitution reuses the nodal right-hand side.
The storage model checks each actual pulse before commit, avoiding a
second search for the maximum possible current.

With the battery switch open, an isolated isothermal string can integrate
relaxation and leakage over one interval, followed by a zero-time voltage
sample. A second bank, a terminal load, another source, dynamic equipment,
thermal evolution or a coupled group retains substeps. Switch events still
split the update at their specified times.

The timing comparison used GCC 14.2, C++20, `-O2 -DNDEBUG -ffp-contract=off`
on the same Linux host. Each run advanced 100 independent EU07 test circuits
for 1,000 ticks of 10 ms with a 40 mΩ cable and a 3 A load with a 50 V
knee. One warm-up pair preceded nine alternating runs per revision.
The table gives median microseconds per tick for all 100 vehicles. The
sums of battery voltage samples matched to eight decimal places.

| Initial condition | Stage 13 (2dca57c) | Stage 14 | Time saved |
| --- | ---: | ---: | ---: |
| Switch open, 80% SoC | 75.263 | 57.797 | 23.2% |
| Switch closed, 80% SoC | 138.918 | 118.483 | 14.7% |
| Switch closed, 20% SoC | 141.166 | 118.053 | 16.4% |

These timings cover electrical updates only. Full AI traffic and rendered
frame rates require a local game installation and a scenery with the
corresponding vehicle wiring.

## Stage 15. Vehicle definitions

The [complete EU07 example](4e_v1/4e.fiz) uses the
[4E test definition](../tests/unit/data/fiz/4e_v1/4e.json) and the NiFe
curve checked in stage 14. For a matching 4E definition, copy just the block
from `LowVoltage:` through `END-LV` after the last closed table. Keep the
vehicle's existing `Light:`, `Power:`, `Cntrl.` and `RList:` sections.
The example is a test profile. The loads, machine constants, compressor,
valve arrangement and winding groups are estimates. Replace these with
vehicle measurements and the actual switching diagram before calibration.

A minimal 24 V example follows. The existing `Light:` line should contain
`LMaxVoltage=24`. This remains the nominal vehicle voltage. The model
calculates the instantaneous terminal voltage.

```text
LowVoltage:
Battery Model=LeadAcid Cells=12 Ah=100 SOC=0.75 R0=0.0006 Rp=0.0002 Tau=25 MinV=1.7 MaxV=2.5 PeakA=150 ChargeA=60 Efficiency=0.9 OCV=0:1.9,0.5:2.02,1:2.12
Link From=Battery To=Control R=0.04 Fuse=60
Load Type=Current A=4 Knee=15
END-LV
```

With the battery switch on, the 4 A load causes a 0.16 V cable drop above
15 V. Opening the switch breaks the link. A load directly on `Bus=Battery`
would keep drawing current. The traction battery in `Power:` and `AccuOCV:`
has independent state, current limits and protection.

### Reading a table

Use one block per vehicle, one row per line and case-sensitive
`Key=Value` pairs separated by spaces or tabs. Put comments on separate
lines beginning with `//`. Use a decimal point, no unit suffixes and
`Yes` or `No` for switches (default `No`). Define names before referring
to them. Each optional branch `Id` is unique. A winding template has its
own name space. A failed load reports the row within the table, starting
at 1 after the header. The end row checks the whole contactor program.
Reloading a valid table builds fresh state. Removing the block restores
the legacy model. Existing definitions need no edits.

- Buses are `Battery`, `Control`, `Converter`, `Starter`, `Auxiliary`,
  `Electronics` and `TrainLine`. The usual `Bus` default is `Control`.
- Use V, A, W, ohms, H, s, Ah, °C and SI mechanical units. `Fuse` is the
  rated current. Omit it for an unfused branch where permitted. Optional
  `I2t` selects a positive melting integral in A²s for a fitted fuse.
- `Link` takes `From To R` and optional `Fuse`. `Jumpers` takes the positive
  local half-resistance of either or both train wires as `Control` and
  `Converter`. The vehicle couplers still have to carry the corresponding
  power flags. A through-wired car can have only the jumper row.

### Battery rows

Each `Battery` adds a series string to `Bus=Battery` by default. Repeat
the row for another string. Keep a positive `Light: LMaxVoltage` for the
main bank. Supply the following fields on the same line.

| Fields | Meaning |
| --- | --- |
| `Model Cells Ah SOC` | `LeadAcid`, `NiFe` or `NiCd`, series cell count, rated capacity and initial fraction from 0 to 1 |
| `R0 MinV MaxV PeakA ChargeA` | Cell ohmic resistance, cell voltage limits, discharge and charge current limits of the string |
| `OCV` | Comma-separated `SOC:voltsPerCell` pairs from 0 to 1 with strictly increasing SOC and nondecreasing voltage |
| `Rp Tau Efficiency` | Lead-acid polarization resistance per cell, time constant and charge efficiency |
| `Rd1 Td1 Rd2 Td2 Rc1 Tc1 Rc2 Tc2` | Nickel cell fast and slow resistance/time pairs for discharge and charge |
| `EffEmpty EffFull` | Nickel charge efficiency at the two ends of the SOC range |
| `Leak LeakTemp` | Optional nickel daily self-discharge fraction at 20 °C and logarithmic slope per K |
| `Temp Ambient CapacitySOH ResistanceSOH` | Optional initial and ambient temperature, remaining capacity fraction and resistance multiplier. Defaults are 20 °C, initial temperature, 1 and 1 |
| `RTemp HeatCapacity Conductance ColdSlope` | Optional resistance slope per K, pack J/K, W/K to ambient and unavailable capacity fraction per K below 20 °C. These default to zero |

### Sources and consumers

| Row | Parameters |
| --- | --- |
| `Rotary` | `J Drag Km Rm Kg Rg V A FieldTime Decay` for inertia, viscous drag, motor and generator constant/resistance pairs, regulation and field dynamics. Output is on `Converter`. Optional `FieldA` and `Reverse` |
| `Supply` | `Drive Bus V R A Efficiency CutIn Rated`. Drive is `Diesel`, `Axle`, `Static` or `DCDC`. Use rpm for shafts and volts for converters. DC/DC also requires `Input` bus |
| `Charger` | `Source Type FeederR CableR Fuse`. Source names a converter branch by Id. Optional `Limit` in A. `Type=BR` requires `Coil PickupV ReverseA Trip` and a reversible machine. `Diode` needs `Drop` in V. `Electronic` needs a positive `Limit` |
| `Starter` | `Bus R` for the cranking motor and leads |
| `Compressor` | `Coil R K J Friction Displacement Efficiency Tank Fuse CutIn CutOut`. Displacement in m³/rad, tank in m³, thresholds in gauge bar |
| `Valve` | `Coil End` for `Front`, `Rear` or `Common` pantograph air valves |
| `Load` | `Type=Resistor R`, `Current A Knee`, `Power W Knee`, `Bulb V W Cold Tau` (optional `Exponent`, default 3.4), or `Motor V R K J Torque`. Cold is the cold/hot resistance ratio and Knee the voltage below which demand becomes resistive |

The charger adds both links from converter to control and from control to
battery. Adding a parallel link can bypass isolation or protection.

A load with no `Device` is continuously connected. Wire switched loads
to a single device per channel. `Front` and `Rear` use the individual
light flag as `Channel` (white left, top, right are 1, 4, 16 and red left,
right are 2, 32). `Cab` takes cab index 0, 1 or 2. Other devices use 0.

- `Bulb` or `Power` drives those lights and `Compartment`, `Instruments`,
  `HaslerBacklight`, `CA` and `SHP`. Only the Hasler illumination follows
  the instrument switch. The speed indication remains independent.
- `WindowHeat` takes a resistor, `Wipers` a motor and `ETCS` a power load.
- `Security`, `Alarm`, `Radio`, `RadioRx`, `RadioTx` and `Doors` take a
  resistor, current or power load. Receive/transmit power is additional
  to the radio's idle consumption.

### Switching and initial faults

`Winding Name V R L Pickup Dropout Close Open` defines a reusable template.
Pickup and dropout are currents. Close and open are delays. Optional
`Economizer` and `ContactR` are resistances. `Starting=Yes` uses the
controller interval. `Coil Id Coil` installs an independent winding
using that template. Charger, valve and compressor rows instantiate their
own windings directly. A `Contact` takes the installed coil Id as `Coil`,
plus `From To R` and optional `NC=Yes`.

`Position At=main:shunt On=K1,K2` gives the complete set of energized
coils. Use `-` for an empty list. Include `Position At=0:0 On=-`. Adjacent
`Phase` rows for a given `From` and `To` describe one transition. Each
has a complete `On` set and an absolute `End` fraction from 0 to 1.
Optional `Closed` and `Open` lists are interlocks. In the 4E example the
28 → 29 transition releases the series and bypass groups in the first
half and requests the parallel group only after both open. All concurrent
coils share the interval from `SCDelay` or `SCDDelay`. A slow or failed
coil can delay the simulated contacts. Traction still follows the
existing controller.

Initial faults include `CellShort=Yes` on a battery, `Open=Yes` on a
battery, winding branch or generator, `ExtraR` on a link, `ShortR` on
a load, `Excitation=Low|High|Loss` on a rotary converter and
`FailedBR=Yes` on the reverse-current relay. A welded contact requires
a closed armature at run time.

Run `tests/unit/eu07_unit_tests --test-case="fiz LV:*"` from the build
directory for the [file and circuit tests](../tests/unit/test_fiz_lowvoltage.cpp).
