# EPA42 traction tests

The fixture uses the running gear, pneumatic brake, controls, couplers, vigilance and
lights of 6d.fiz.inc. The two include arguments are resolved as 64 t including
the pack and 4.0 bar maximum cylinder pressure (the 6D1 reference in
tests/unit/data/fiz/sm42_v1/6d1.json). Mred adds 10 t of inertia without
increasing normal loads. End 0 is the long hood. In either direction the two
LSa-430 motors drive axles 3 and 4 under the short hood.

The OCV curves, resistances, time constant, protection limits, motor fit and
intermediate field steps are test inputs pending TS8u and LSa-430 measurements.
The 6D compressor setting is retained. The test begins with
charged reservoirs and does not qualify continuous compressor operation.

## Automatic starting

epa42-test.fiz keeps the manual reference run and its constant 2 V per cell.
epa42-psr.fiz uses the same chassis and electrical circuit with AutoRelay=Yes.
The handle selects the highest permitted camshaft notch. The PSR in the S2
branch allows each step from 1 through 13 when the absolute motor current is
strictly below 150 A in either setting (IminLo and IminHi). The 540 A motor
overload setting and the pack limits are separate. The first notch needs 0.5 s
and the next one needs more than 0.1 s after a switch. Reducing the command
does not require a fall in current. Two branches are allowed in reverse for
this test. With the one-branch restriction, the camshaft stops at 7.

The automatic fixture uses a provisional linear 1.90 to 2.00 V per cell over
0 to 100% SOC to exercise unequal section voltages. All runs start with zero
polarization. This slope is a test assumption, unsuitable for range estimates.

### Electrical checks against figure 2

The table describes steady contact states. The simulation solves the equivalent
circuit of each state, with ideal diodes and identical motor branches. It does
not model contact overlap, switching arcs or diode voltage drops.

| Notches | Connection | Ideal diode paths under traction |
| --- | --- | --- |
| 1 | 4P | DA1 and DA3 connect the first pair in parallel, DA4 and DA6 the second. DA2 and DA5 carry the respective pair totals. |
| 2–3 | 2S2P | SA1 and SA3 close. DA5 carries the SBA1 + SBA2 string and DA2 the SBA3 + SBA4 string. |
| 4–14 | 4S | SA2 also closes. The same current flows through all four sections. |

A weak source blocks when the bus exceeds its open-circuit voltage. The diode
test checks both sides of this transition at 4P and 2S2P. With SBA4 at 50%
and the others full, the thresholds are 675 A and 112.5 A respectively.

* On 4, open SO7 and SO8 insert 2 × 0.36 ohm. On 5, open SO1 through SO6
  insert 2 × (0.06 + 0.12 + 0.24) ohm. The fall in current already releases
  the PSR, so 5 lasts one switching delay (0.11 s in the 10 ms run).
* Through 7 the two motors share the series path via DS. On 8, SR1 and SR2
  close, DS blocks and each branch has 0.72 ohm of starting resistance.
  The four sections now supply twice the motor current.
* From 11 through 14 the field fractions are 100%, 71.5%, 45% and 28.5%.
  The two intermediate characteristics are estimates.

## Reproduce

Build eu07_unit_tests and run the following in a writable output directory.
Use the path to the executable from your build.

```sh
EU07_EPA42_TRACE=1 /path/to/eu07_unit_tests --test-case='EPA42:*'
```

The tests read both definitions directly from the source tree. No installed data,
SVN checkout, cab model or graphics are required. The optional switch writes
semicolon-delimited files, replacing previous traces of the same name.

* epa42-drive.csv covers the manual run on level track without a wire. Driver
  commands advance one notch at a time. At 36 km/h the driver returns the
  controller to zero. Five seconds after the camshaft reaches zero the driver
  applies the FV4a service brake.
* epa42-slip.csv covers a separate first-notch start at track friction 0.06,
  compared with 0.15 for the complete run. These are track inputs to Polach,
  distinct from the constant coefficient in the static adhesion check.

* psr-full.csv, psr-partial.csv, psr-weak.csv and psr-reverse.csv record a
  single request for 14, followed by a request for zero. Starting SOC is 100%,
  60%, 60% with SBA4 at 30%, and 100% in reverse, respectively. For the
  switching currents compare the last row of the previous notch with the
  first row of the new one. Im is signed, Ibat is positive on discharge.

Each row represents one 10 ms force calculation. Speed, distance and controller
positions apply at the beginning of the interval. Charge and energy include that
interval. Im is current through one motor. Ibat feeds all parallel motor branches.
Q1 through Q4 follow the physical sections through contactor changes. The trip
codes follow StoragePort::Trip, with zero meaning no trip. Section numbers start
at one, with zero meaning none. Motor overload is reported separately.

## Five-kilometre verification runs

Use the stage 6 automatic definition unchanged. From a writable output directory run
the following with a build of eu07_unit_tests. The route experiments are opt-in
because they replay an entire consist to locate the braking point and write CSVs.

```sh
/path/to/eu07_unit_tests --no-skip --test-case="EPA42 route:*"
```

The four-coach run comes first in source order. The other cases use two, three,
five and six coaches. For each train this writes or replaces epa42-5km-N.csv.
No timetable, reference speed, acceleration or energy is fed into the test.

* Each loaded coach is a 52 t proxy. The 102A dimensions (24.210 × 2.932 ×
  3.980 m) come from the [museum record for Bh 50 51 29-19 213-2](https://muzeumkolejnictwa.pl/wp-content/uploads/2023/03/Oferta-sprzedazy-Wagonu-osobowego-typu-RYFLAK.pdf).
  Running gear, drag, couplers and the ESt4 brake are from the repository's
  11xa_v2/93a. The brake pipe and screw couplers connect the consist.
* Level, straight track, no wire, friction input 0.15, steps of 10 ms. Start
  with released brakes, 8 bar in the main reservoir and 5 bar in the pipe.
  The preparation holds are released before the run. The pack starts full at
  20 °C. Only traction current is drawn from it. The reported electrical
  energy is the integral at its terminals, including starting resistors.
* Command 14 from rest. Command zero halfway along the route. Record separately
  when motor current reaches zero. Apply the full service brake. On replay,
  move only the brake command by the remaining distance to the 5 km marker
  until the train stops within 0.5 m. No part of the driver uses the published
  trip times or energy, and no vehicle or relay settings are changed.
* The published time comparison excludes dwell. Start at the first step of
  motion (lead speed above 0.00001 m/s). Stop at the first of 100 consecutive
  steps with all vehicle speeds below 0.001 m/s. The trace clock starts with
  the handle command, so exclude the initial relay delay and the confirmation
  interval. Use step_start_m for command locations and s_m for the end of the
  interval. Actual is the camshaft position used to compute force, notch_end
  is its value following the movement. int_kWh is integrated every step even
  where the output is decimated. Times and energies in the 1976 paper
  (topic 3252/17, p. 53, table and figure 3) are independent comparisons.
