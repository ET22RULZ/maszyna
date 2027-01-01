# EM10 (405E) traction circuit

This first component runs on the test bench. The simulator does not select it for any
vehicle yet. No game data or new .fiz keys are required.

## Electrical model

The 405E DTR, volume I, chapter III N, sections 2.3 and 3.11 and the main circuit
diagrams describe two thyristor converters. PT1 feeds ST1 and ST2 in series and
PT2 feeds ST3 and ST4. The inputs to `physics::em10::TractionCircuit` are the filter
voltage, permissions for both groups, one current order in amperes per group,
four motor speeds in rad/s and the time step in seconds. Use one instance per
locomotive. The component returns shaft torques in motor order and motoring
current at the filter. Apply the gear ratio and efficiency once outside it.

The controller ramps up to 310 A in six seconds. A smaller request immediately
reduces the reference. Each group solves for the mean duty d that gives the
requested current I in this step.

    d U = (omega1 + omega2) flux(I, d) + 2 R(d) I + L (I - Iprevious) / dt

At either voltage limit the circuit solves the same equation for current.
With the gates blocked, stored energy can sustain current through the freewheel
path. The line supplies d1 I1 + d2 I2. The optional group inductance defaults
to zero until a value for the reactor and motors is available. The dynamic
tests use a synthetic inductance. Motoring assumes both motors rotate in
the commanded direction. Rollback and braking require separate circuit states.

The field current fraction is interpolated through (d, fraction) points
(0.80, 0.97), (0.84, 0.75), (0.90, 0.69), (1.00, 0.50).
The first pair marks the assumed start of weakening. The second duty comes
from 300 Hz times 2.8 ms. The nominal pulse readout clamps to published
frequency and pulse duration ranges. In the gaps and below minimum duty it
does not reconstruct individual switching cycles. At full conduction there
are no switching pulses. Phase offset and ripple are outside the mean model.

## Motor calibration

The input was the reconstructed LKa493.txt table for 1500 V per motor.
Parts of the 75% curve are estimates. Treat its 100% column as the normal
field with the permanent shunt already present. Fitting the loss
1500 I - M omega against I squared gives the following effective coefficients.

| Field curve | R per motor (ohm) | Reference loss (W) |
| --- | ---: | ---: |
| Full | 0.6319 | 8147 |
| 75% | 0.5175 | 8147 |
| 50% | 0.5597 | 8147 |

These values include model losses and cannot identify the physical winding
resistances. Flux at each sample is (1500 - R I) / omega. Interpolate it in
current and field. Below the first sample, extrapolate towards zero flux at
zero current. Scale the loss torque down linearly below the reference speed.

The three bench curves up to 310 A contain 674 points in total. For each
point, hold the branch at its tabulated current and find the motor speed
at 1500 V per motor on the corresponding field curve. The largest errors
against the source table were 0.67% in speed and 0.68% in shaft torque
(rounded up). This checks interpolation against the fit data. Independent
validation against locomotive measurements remains open.

## Checks against the DTR

At 3 kV and 310 A per group, with 1.1 m wheels and a 4.437 ratio, the model
reaches 50% field at about 30.6 km/h. The DTR gives 31.8 km/h. At 23.7 km/h
it gives 75% field and the model gives about 70%. Keep both deviations visible
when refining the field law. Do not force transitions at fixed speeds.
The continuous rating of 122.2 kN at 28.2 km/h is a separate operating point
from maximum starting current.

Before enabling this circuit in a vehicle, connect the controls, contactors,
filter and protections, axle torques, line current, ammeters and snapshot
state. NJH notch currents and the inductance need confirmation. Rheostatic
braking, blending, UPZ and multiple working are separate steps.
