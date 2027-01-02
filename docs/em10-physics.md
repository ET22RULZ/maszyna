# EM10 (405E) traction circuit

## Vehicle integration

The EM10 traction and rheostatic brake model runs in `physics::Vehicle` when the `Engine:` section
selects `DCControl=Thyristor`. Ordinary series motors keep the resistor drive.
The following fragment illustrates the keys to merge into a test vehicle.
Keep the remaining brake, reservoir, compressor capacity, protection and cab data of the test vehicle.

```text
Wheels: D=1.1 Axle=BoBo AdhesionModel=Polach
Power: EnginePower=CurrentCollector CollectorsNo=2 MinPress=3.5 MaxPress=5
Light: LMaxVoltage=110
Brake: MinCP=7 MaxCP=8 CompressorPower=Main
Engine: EngineType=ElectricSeriesMotor DCControl=Thyristor Volt=3000 Trans=16:71
Cntrl. MCPN=14 SCPN=0 EIMCtrlType=0 LineContactorsInterlock=MotorBlowers MotorBlowersStart=Manual ConverterStart=Manual CompressorStart=Manual PantCompressorStart=Manual
```

Set a positive `PWR` in `Param.` before `Power:` and keep the vehicle's
collector limits. The drive uses `TransEff` once, at the wheels. It needs four
powered axles, no `RList` or `MotorParamTable0`, and no secondary controller.
A release without the thyristor drive cannot run this definition. Deploy
the simulator change before any corresponding game data.

NJH zero removes the current order while SG stays latched. Positions 1
through 14 set the current order in each selected group. The optional
`NJHCurrents` on the same `Engine:` line
takes 14 strictly increasing values in amperes, separated by colons, with
0 < I <= 310. Without it the loader logs a provisional linear schedule
`310 * notch / 14`. This is a test assumption pending the NJH calibration.
`ChopperInductance` on that line sets the total inductance of one group in H.
It must be finite and non-negative.

## Starting and selecting groups

1. Switch on BA and activate the desk. With low control air pressure,
   isolate the small reservoir from the empty main pipe and run WDSP
   until PCPA picks up. Raise the pantograph. Return NJH and NK to zero
   before closing WS. Switch on WDP and WDC. Reconnect the air supply
   once the main pipe can maintain the pressure.
2. Start the motor blowers with DSW. Wait for parallel operation. With
   the auxiliary equipment ready and both handles still at zero, press
   `motorconnectorsclose` (WG). The group circuit holds after the button is
   released. Use `motorconnectorsopen` to drop it.
3. Move NK with `reverserincrease` or `reverserdecrease`. One step from zero
   selects both groups in manual control. Set NJH after selecting NK.
4. To change direction, return NJH to zero, let current decay in both
   branches and slow below 2 km/h. PBN blocks passing into or out of neutral
   until both conditions hold. Changing between manual and automatic in the
   same direction at NJH zero is possible on the move.

The cab key displays NK from +4 to -4. The table follows the NK contact
programme and notes 11 and 15 on the supplied 405E diagram. PT1 feeds
ST1 and ST2, PT2 feeds ST3 and ST4.

| NK | Cab key | Desk A | Desk B |
| --- | ---: | --- | --- |
| P1 | 4 | PT1 | PT2 |
| P2 | 3 | PT2 | PT1 |
| PA | 2 | Both, automatic | Both, automatic |
| P1.2 | 1 | Both, manual | Both, manual |
| 0 | 0 | Neutral | Neutral |
| T1.2 | -1 | Both, manual | Both, manual |
| TA | -2 | Both, automatic | Both, automatic |
| T2 | -3 | PT1 | PT2 |
| T1 | -4 | PT2 | PT1 |

WG picks up the eligible groups. NK selects among them. Opening WS or
losing supply releases both holding circuits. Press WG again after restoring
the supply and restarting ventilation.

## AI driver

The AI operates the controls of a single EM10 or the master desk of a
directly coupled pair. Use the same vehicle and jumper settings as for
manual driving. The AI follows the normal orders for the pantographs,
departure, acceleration, brake pipe and securing the train.

1. With BA on and the desk active, the AI attends the small compressor
   and air cock of each locomotive locally. It reconnects each manual
   cock when that locomotive's supply pipe exceeds 4.5 bar.
2. With traction voltage present, it returns NJH and NK to zero and
   closes WS I and, where fitted, WS II. A conventional ground or motor
   relay that requires a direction for reset gets a temporary direction
   before this step. Each breaker still checks its own protections.
3. It starts WDP, WDC and the blowers. The AI waits for each fitted
   converter, air pressure, filter bypass and ventilation interlock.
   It operates WG and checks that the contactors hold on both locomotives.
4. It selects P1.2 or T1.2 relative to the occupied cab. Each request
   for more power moves NJH up one current notch. The standard AI
   controls the speed through these steps. It does not set NV or use
   the resistor drive's field weakening and changeover logic.
5. For service braking with the locomotive alone or a pair without
   wagons, the first brake request takes NJH through zero and 0H to H1.
   Subsequent requests increase it up to H5. A decrease from H1 returns
   straight to neutral. The normal air controls remain available for
   further braking, stopping below the ED cut-off and forced pneumatic
   or emergency braking. With wagons the train brake governs the demand.
   An EStED distributor can then request ED through its pilot pressure.

If WG drops, the AI has to prepare the circuit again. It cannot change
through neutral while PBN holds NK. It checks selector agreement on II
and retries a missed step before applying power. The local operations on
II represent crew preparation. They do not add new jumper connections.
The choice of manual running positions and the use of H1–H5 for light
engines are AI driving policies.

## Traction motor ventilation and isolation

The 405E DTR, volume I, III N sections 3.6 and 5.3.1–5.3.3 (PDF pages
28, 40 and 43) describes the group contactors and motor blowers. The
physical connections stay the same from both desks in either direction.

| Motors | Converter | Blower | Contactor | Disconnector | Overcurrent relay |
| --- | --- | --- | --- | --- | --- |
| ST1, ST2 | PT1 | MW1 | SG1 | OS1 | PN1 |
| ST3, ST4 | PT2 | MW2 | SG2 | OS2 | PN2 |

On the thyristor drive, `LineContactorsInterlock=MotorBlowers` enables
individual ventilation interlocks. Other interlock settings keep their
existing behaviour. OS and PN apply in either case. For manual operation
use momentary cab buttons with `MotorBlowersStart=Manual`. A maintained
start signal can restart the fans when power returns.

* With PAW in normal position, either `motorblowerstogglefront` or
  `motorblowerstogglerear` acts as DSW. MW1 and MW2 start in series
  and keep running after release. The model allows WG after the transfer
  to parallel. The PSRW1 delay of **1 s** and waiting for transfer before
  WG are provisional. Use `motorblowersdisableall` (DWW) to stop both.
* An open fan circuit interrupts both motors in series. In parallel only
  the affected group drops out. The healthy pair remains available for
  traction and ED if NK selects it. Closing the cutout alone cannot pick
  up the lost SG.
* For emergency starting, stop both fans, release WG and return NK and
  NJH to zero. Set PAW to the healthy fan, release DWW, press DSW and
  then WG. The selected motor starts directly. A latched PN or open OS
  still blocks its group. After repair repeat with PAW set to both.
* The model accepts OS changes with WS open, WG released, both handles
  at zero and motor currents at zero. These operating restrictions and
  the PAW change conditions are conservative assumptions.

| Command | Effect |
| --- | --- |
| `em10pawboth` | Select both blowers (default) |
| `em10pawmw1`, `em10pawmw2` | Select only MW1 or only MW2 |
| `em10os1toggle`, `em10os2toggle` | Open or close the corresponding motor disconnector |
| `em10mw1cutouttoggle`, `em10mw2cutouttoggle` | Simulate or clear an open blower circuit |

These commands have no default key bindings. The cab dictionary reports
`em10_sg1` and `em10_sg2` after NK selection, `em10_os1_open`,
`em10_os2_open`, `em10_mw1`, `em10_mw2`, `em10_mw_series`,
`em10_mw1_cutout` and `em10_mw2_cutout`. The simulation encodes
`em10_paw` as 0 for both, 1 for MW1 alone and 2 for MW2 alone.
Snapshots store the holding circuits, PAW, OS, fan cutouts, operating
mode and elapsed series time in `em10cool`. Older saves require a fresh
start when the fan interlock is enabled. Fan current, motor temperature and
contactor transients remain outside this model.

## Overcurrent protection and restart

The 405E DTR, volume I, III N (PDF pages 10, 20, 25, 28 and 34) describes
three protections. The simulator checks both physical armature currents
independently of desk and direction, and the current through WS separately.

| Protection | Pickup used in the model | Result |
| --- | ---: | --- |
| Converter via NUL | 400 A per converter, provisional | Block firing, open WS and inhibit closing it |
| PN1, PN2 | 450 A per branch | Keep the corresponding SG open after WS is reset |
| WS direct release | 800 A on the line | Open WS without setting PN or NUL |

The scan gives approximately 450 A for PN and specifies a lower setting
for the converter. A fast pulse can reach both thresholds. WS uses the
nominal value of 800 ± 40 A without a random tolerance. Its input includes
mean converter draw, filter precharge and the vehicle's other HV current.
Opening WS releases WG and SCF and drops UPZ. Existing motor current can
still decay through the freewheel path.

For a simulator test, start with both groups and set equipment fault
`0x40` (PT1) or `0x80` (PT2). These bits affect only the thyristor drive.
The normal 310 A regulator cannot reach PN. While the affected converter
is firing, the model checks whether a missed turn-off could reach either
pickup. It solves the voltage balance for one 9.8 ms full-conduction pulse
from the regulated current, holding the last available flux value above
310 A. The assumed pulse duration is independent of the physics step.
Only the protection sees the prospective peak. This approximation omits
relay travel times and the detailed fault waveform.

1. Return NJH and NK to zero, observing the reverser interlock. Reset needs
   an active desk, low-voltage supply, WG released and zero motor current.
   These conditions are conservative modelling assumptions.
2. With WS open, use `universalrelayreset1` to release NUL. This is the
   default when button 1 is unassigned and no other button has the NUL
   function. To map it explicitly, set e.g. `RelayResetButton2=256` in
   `Switches:` and use `universalrelayreset2`.
3. Close WS, restart ventilation if required and use WG again. A latched PN excludes its branch in traction
   and ED, even with both groups selected. Two latched PN relays inhibit WG.
4. To restore a branch, clear its simulated fault and release WG with the
   controllers at zero. Use `motoroverloadrelayreset` (mask 4) and press WG
   again. Each PN with its fault cleared can reset independently. Neither
   button closes WS or WG.

The cab dictionary exposes `em10_pn1` and `em10_pn2` (LU5 and LU6, PDF
page 56) and `em10_nul`. The existing overload lamp and `fuse` include all
three indications. The common fuse in the traction circuit remains separate.
Snapshots append PN1, PN2 and NUL to `em10sg`. Older four-value records
start with the three relays clear.

## UPZ speed control

The 405E contact programme and DTR volume I, III N section 3.12 give NV
twenty positions. On an active desk use `speedcontrolincrease` and
`speedcontroldecrease` to move one stop per press. The speeds in km/h are
0, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20, 30, 40, 50, 60, 70 and 80.
NV can be preset in manual control. The cab dictionary exposes the target
in `speedctrl` and UPZ engagement in `speedctrlactive`. NK selects UPZ.
The generic cruise switch and its train brake intervention are disabled.

1. With WG latched and NJH at zero, select PA or TA and a positive NV.
2. Advance NJH to set the current ceiling per group. UPZ can order traction,
   coast or rheostatic braking within that limit. Reducing NV on the move
   can bring in ED. UPZ never requests pneumatic supplementation, even
   when ED cannot hold the target (III N section 3.10).
3. Return NJH to zero to coast. This retains NV and permits a change to
   manual control in the same direction. Releasing the desk clears NV.
   The model also treats NV zero as coast pending confirmation of that stop.

Manual NJH braking, the independent brake, a service application at the
train valve, an EStED pilot demand or cylinder pressure above 1.45 bar
(PHS, III N, PDF page 31) suspend UPZ. Loss of traction permission also
resets the regulator. The driver can still request blended braking.

The DTR describes RUPZ signals. The following control law is provisional.
The simulation uses vehicle speed and a PI regulator with proportional gain
0.30 per km/h and integral gain 0.04 per km/h per second. Its signed output
is a fraction of 310 A in traction or of full ED demand in braking, bounded
by the NJH fraction. If the interpolated ED armature current still exceeds
the ceiling, field current and force fall in the same proportion. Integration
is limited to errors within 1 km/h and pauses during wheelspin or saturation
in the direction of the error. A change of NV clears the integral, as does
an error outside that band opposing the stored effort. Snapshots save it
under `em10upz` alongside the existing `speedctrl` and `speedctrlstate`.
The insufficient ED warning and individual speed sensor faults are pending.

## Multiple working

The 405E DTR, volume I, III N sections 3.5–3.12, 5.3 and 7.2 (PDF pages
26–28, 30, 33, 43 and 54) describes a pair of locomotives. For a test,
couple two thyristor locomotives directly. Use matching `ControlType`
values on the joined ends and include the control cable (flag 4) in both
the allowed and the actual coupling. A coupling of 39 combines the screw
coupling, brake pipe, main reservoir pipe and control cable. The control
cable does not supply traction voltage.

1. Activate the outer desk of locomotive I with the controllers at zero.
   This assigns the remote role to locomotive II. The simulation uses
   cab activation and the jumper in place of separate multiple-working
   switches. Either end of II may face I.
2. Prepare BA and pantograph air on each locomotive. Close WS I and
   WS II separately. Start WDP, WDC and ventilation, then press WG. The start
   and stop pulses operate both sets of blowers. The PAW setting, OS
   disconnectors, fan cutouts and SG holding circuits belong to each
   locomotive. A failed pickup requires a new WG command.
3. Select NK and set NJH on I. The model represents the selection on
   wires 208 and 209 by sending the NK position. The crossed jumper
   determines the orientation of II. Each locomotive uses the desk table
   above for single-pair running. Its own PBN can refuse a change. A
   selector mismatch inhibits traction and ED on II. Return through
   neutral at rest after current decays to synchronise the selectors.
4. In PA or TA set NV only on I. Its UPZ supplies the automatic current
   or ED order. II uses the latest computed order, which can be one
   physics step old if II runs first. Both use the current calibration
   of I and apply local supply, adhesion and protection limits. Manual
   NJH braking reaches both locomotives. Each computes its own air
   supplement. Automatic ED alone never requests make-up air.
5. Release the desk to clear both sets of controls. Removing the cable
   also clears the remote orders and drops SG on II at its next traction
   step. After reconnecting, activate the desk again. Snapshots record
   the remote role in `em10remote` and recompute the UPZ output on I.

Use `linebreakerclose` and `linebreakeropen` for WS I. Use
`linebreakercloseb` and `linebreakeropenb` for WS II (cab controls
`mainb_on_bt:` and `mainb_off_bt:`). The second button needs a paired
EM10 behind the active master desk. Each WS checks its own interlocks.
The main cab button always acts locally on this drive. Scripts can still
request a consist-wide operation explicitly through the vehicle API.

In the leading cab dictionary `em10_multiple` indicates a recognised
partner. `em10_ws1` and `em10_ws2` report the two breakers.
`em10_l12` reports PN, NUL, NP or NC on either locomotive and
`em10_l13` identifies such a trip on II. The detail keys for II are
`em10_remote_pn1`, `em10_remote_pn2`, `em10_remote_nul`, `em10_remote_np`
and `em10_remote_nc`. Individual jumper faults and complete lamp
circuits remain outside the model.

The running test uses two vehicles with 4E auxiliary equipment and brakes
on a 3 kV track. It checks both armature ammeters at NJH 7 and both speeds
after switching to PA with NV at 20 km/h. It is an integration check.

## Auxiliary circuits and line breakers

The reference is the 405E DTR, volume I, III N sections 3.2.4, 3.4,
4.2, 4.5, 5.1–5.2, 5.5, 5.7 and 5.9–5.10. WDP and WDC use the existing
consist commands for the functions of wires 415 and 419. Their timers,
pressure switches, sources and protections are local.

| Device | Behaviour in the simulation |
| --- | --- |
| BA and MP | BA feeds the control circuit during starting. Once MP regulates, it supplies 110 V and can charge BA. Losing both sources opens WS and prevents closing WS or WG. |
| WDSP and PCPA | With WDSP selected, the small compressor cuts in below 3.5 bar and out above 4.5 bar. PCPA picks up above 4.5 bar with control power and opens WS below `MinPress` independently of the voltage relay. |
| WDP and SSP | With WS closed and power present, MP starts through RRP. PTP releases at 3 s. PCP closes SRP to bypass RRP at 4 s. Interrupting the start clears both timers. |
| WDC and SC | MC runs directly from 3 kV. With WDC on, PCC starts it below `MinCP` and stops it above `MaxCP`. It pumps immediately. PTC masks NC for the first 4 s of each run. |
| NP and NC | An overload after the starting interval opens the affected WS and stops both machines on that locomotive. The other WS stays closed. |

The cab dictionary provides `em10_control_voltage` in volts, `em10_ptp`
and `em10_ptc` during starting, `em10_srp` for the bypass, and `em10_np`
and `em10_nc` for trips. To test NP, set equipment fault `0x04` with
WDP on. For NC use `0x08` with WDC on and pressure below cut-in.
Clear the fault, turn off the corresponding switch and use
`converteroverloadrelayreset` with control power available. A universal
button assigned mask 8 also works. Close WS again with both controllers
at zero. Snapshots store the timers and NC in `em10aux`, the WDSP
selection in `em10wdsp` and NP in the existing converter state.

The model assumes regulated output and NP protection at PTP release.
It uses simulated overload inputs without calculating motor inrush or
relay currents. The 3.5/4.5 bar WDSP and 7/8 bar PCC settings are
provisional readings of the scan. Control air shares the pantograph
reservoir. The battery uses the simulator's voltage model and its
release threshold of nominal voltage divided by 1.57 (about 70 V).
A traction test without `LMaxVoltage` bypasses the control voltage and
PCPA prerequisites. Use the complete supply definition for startup tests.

## Filter and traction release

The 405E DTR, volume I, chapter III N, sections 2.2 and 3.5–3.8 describe
the RF charging path and the PCF and SCF interlocks. CF charges in neutral
as soon as WS supplies voltage. The model integrates the RC response
exponentially. The PCF pickup is read as 2300 V on the scan. SCF then
shorts RF and both converters may fire from the next physics step.
The same threshold is used for dropout until a separate setting is known.
The optional `Engine:` values `FilterResistance=100` (RF1 + RF2 in ohms)
and `FilterCapacitance=0.005` (CF in farads) are provisional defaults.
They give a 0.5 s time constant and pickup after about 0.73 s at 3000 V.
The model counts the charge to line voltage in the step SCF closes,
without modelling the LF transient. Loss of supply clears CF immediately.

Both converters require a direction, a live supply, a closed breaker, SCF,
the selected group, the existing motor contactor permissions and inactive ED
braking. The regulator runs in neutral too, so the line current clears on
cutoff. Ammeters 1 and 2 show
the two armature currents. Ammeter 0 includes converter input and precharge current
before the vehicle adds auxiliaries. The vehicle uses the larger armature current
for `Im`. With Polach adhesion each axle has its own speed and force.
The axle order from the front coupler is ST1, ST2, ST4, ST3.

Snapshots store NK, filter voltage, SCF and WG under `em10sg` and both
groups under `em10pt`. Each has its ramped order,
current, duty and two motor torques. Field share and wheel force shares
are reconstructed on load. The full movement test borrows 4E auxiliary
equipment and brakes to check starting under 3 kV and returning to zero.
It is not a performance measurement of a complete EM10.

## Wheelspin control and sanding

The 405E DTR, volume I, III N (description of CBL and the sanding valves,
PDF pages 22–23 and 34) describes speed signals from WSLA and the PCB relay
that energises the sand valve when CBL detects slip. The scan does not give
the intervention thresholds or the converter current law. Independent
current reduction by bogie and the following settings are model assumptions.

Use `AdhesionModel=Polach` on the `Wheels:` line for four independent wheel
speeds. The model uses the simulated speed of the locomotive as a reference.
Each PT sees the larger positive rim speed excess of its two axles in the
commanded direction. PT1 watches axles 1–2 and PT2 watches 3–4, counted
from the front coupler, whichever desk is active. The common wheel model
supplies one speed to both regulators. In either model all driven axles
can spin together.

* Above 0.25 m/s of excess speed (the simulator's wheel slip threshold),
  reduce the affected current order at 620 A/s. Begin at the lesser of the
  previous order and actual armature current. The electrical balance still
  determines the current, including decay through the freewheel path.
* At or below 0.125 m/s, resume the normal six-second ramp towards the
  current NJH setting. A lower command takes effect immediately. Removing
  traction resets the intervention. SG stays closed during wheelspin.
* The two intervention flags are stored under `em10slip` so a saved game
  resumes correctly between the two thresholds. Older saves start with
  both flags clear.

Either intervention requests local automatic sanding. A rim running more
than 0.25 m/s slower than the vehicle during braking also requests sand
with the drive supplied. This leaves ED current control and the pneumatic
anti-slide valve unchanged. The simulation uses the existing sand system.
Set a positive `SandCap` in `Param.` for a usable supply. `AutoSand=No`
or disabling automatic sanding leaves current reduction active. The
driver's manual request survives release of PCB. The other locomotive's
sand valves in multiple working are outside this model.

## Rheostatic braking and air

Use a cab with `jointctrl` to operate both sides of NJH. The thyristor drive
assigns six negative stops to the existing split dynamic brake control.
These override `DBPN` and `SplitEDPneumaticBrake`. The first step back from
zero selects 0H, which inhibits traction and leaves the brake released.
The next five stops request braking on the locomotive alone. A separate
independent air brake remains usable. The neutral on the motoring side
(0J) still shares the simulation's zero. No negative position indexes RList.

The 405E contact programme gives five braking positions. Figure 4 in
405E-I-II A, attachment 3 gives four force curves. This provisional
assignment uses the peak of each curve as the requested wheel force,
with H2 halfway between the lowest two. The plotted force is already at
the wheels and includes all four motors. It receives no second gearing
or efficiency correction.

| NJH | Joint position | Request (kN) | Low-speed current sum (A) |
| --- | ---: | ---: | ---: |
| 0H | -1 | 0 | 0 |
| H1 | -2 | 58 | 200 |
| H2 | -3 | 72.5 | 225 |
| H3 | -4 | 87 | 250 |
| H4 | -5 | 120 | 300 |
| H5 | -6 | 155 | 350 |

DTR III N sections 2.4, 3.9 and 3.10 describe the separately excited
generator circuit. SH closes on each selected pair once motoring current
has decayed. At release, current falls to zero before SH opens on the next
step. Reapplying power waits for SH to open. SG selection is retained.
A single pair supplies half the plotted force on its two axles. The force
opposes actual motion in either direction. The two ammeters indicate the
armature currents with the opposite sign. `em10ed` saves SH, SHR, currents,
force and independent air demand alongside the normal controller position.

At and above 50 km/h the model uses the series connection (16 ohm),
100 A armature current and approximately 1.2 MW at the wheels for H1–H5.
Below 50 km/h SHR closes for the parallel connection (5.5 ohm).
H1 holds 160 A to 33 km/h, H5 holds 250 A to 21 km/h. Below each knee
the sum of armature and field currents stays constant. The intermediate
knees and field currents are estimates. Force is interpolated from the
figure independently of the current readouts. This is a steady-state
approximation. It leaves out commutation transients, fan loads and the
power taken by PT for excitation. No braking energy returns to the wire.

For train brake blending use `BrakeValve=EStED` in the vehicle's `Brake:`
section. This existing distributor gives a pilot pressure and accepts
continuous ED relief. Other distributors retain their normal pneumatic
train braking. The test uses EStED as a proxy for PHED. Above a provisional
0.05 bar deadband the pilot pressure divided by MaxBP requests a fraction
of 155 kN. The stronger of this and NJH sets the order. The model credits
the delivered ED force against each request and the air system takes the
larger residual. Below 2 km/h or on losing supply the full request passes
to air. This assumes a linear force-to-pressure conversion and has yet
to be calibrated with the EM10 rigging. The local valve does not vent
the brake pipe.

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
the commanded direction. Rollback under power remains outside this model.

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

Filter discharge and LF dynamics, ED slide current regulation,
excitation losses, PHED and UPZ calibration remain separate steps.
