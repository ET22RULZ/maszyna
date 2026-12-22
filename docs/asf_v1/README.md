# ASF EL 16/04 with the EPA42 traction battery

Use `asf.fiz` with the lead-acid capable build. This is a standalone candidate
for the existing ASF vehicle data. Keep a copy of the previous definition.
There is no change to the cab, SVN, global motor equations or other vehicles.
The main switch is manual. Turn on the battery, activate the cab, close the
main switch at zero, select a direction and advance one notch at a time.

## Connections

The two 7 Pz 455 sections each contain 28 cells and store 455 Ah at C5.
The 50.96 kWh nominal total stays the same when the sections change over.
The pack preserves each section's charge and polarization during switching.

| Notches | Sections | Motors | Current per section for motor current I |
| --- | --- | --- | --- |
| 1–3 | parallel, 56 V / 910 Ah | series | I / 2 for equal sections |
| 4–6 | series, 112 V / 455 Ah | series | I |
| 7–9 | series, 112 V / 455 Ah | parallel | 2 I |

The three states in each group use four coils in series, three in series,
then two parallel pairs of series coils. Only 3, 6 and 9 are running notches.
This is a driving instruction. There is no timer forcing the controller on.

The EL 16 has no starting resistors. To work on the existing EPA42 branch,
the definition encodes the extra field resistance in the branch resistance
column of RList. The battery solver uses Mn × WindingRes + R + CircuitRes.
The effective resistance per motor is 0.470613, 0.349614 or 0.182802 ohm.
R is twice the difference from the minimum for two series motors and once
the difference for parallel motors. The simulator still sets ResistorsFlag
on the six intermediate notches. Resistor ventilation is off.

## Calibration limits

The 12 t mass, B arrangement, 650 mm wheels, two GFM 2609 a 34 motors,
0.90 gear efficiency and 6 km/h limit follow the EL 16/04 data sheet.
The 25:636 pair encodes the aggregate 25.44 ratio. Both axles share the
vehicle adhesion model. Chain slack and separate chain forces are omitted.
The GFM fit uses the supplied tractive effort and speed curves. The weakest
field has zero mfi0 so torque does not change sign at small positive current.

The OCV curve, R0, Rp, time constant, cell voltage limits, charging parameters
and switch delays are estimates. R0 and Rp are per cell. The 56 V lighting
supply uses the legacy auxiliary model and does not drain an individual
traction section. Do not use this definition to predict range or charge time.

The circuit list specifies two 140 A releases (320) and 200 A fuses (700).
The measuring points and trip curves still need verification. For now the
motor relay uses 140 A per motor with the existing half-switch-delay logic.
The battery has a 200 A instantaneous limit per section, without a fuse
heating model. A 140 A hard section limit would prevent the 2 × 96 A
hourly point at notch 9. The 91 A C5 discharge rate is a capacity reference.

Source pages in the supplied scans: a.pdf 5, 14, 34–39, b.pdf 12–13, 19, 27,
c.pdf 22–23 and 39. The traction graph is ASF_1.webp, section 7.

## Regression tests

Build eu07_unit_tests and run `eu07_unit_tests --test-case="ASF:*"`.
The tests load this file through the vehicle loader, prescribe speeds in
both directions, check current and charge across both topology changes,
hold 2.8 km/h for 60 s and check coasting and both protection paths.
The target at 2.8 km/h is 20 kN with 96 A per motor. This is a fixed-speed
electrical test before adhesion, not a timed run or a thermal rating test.
