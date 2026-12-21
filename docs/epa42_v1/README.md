# EPA42 manual traction test

The fixture uses the running gear, pneumatic brake, controls, couplers, vigilance and
lights of 6d.fiz.inc. The two include arguments are resolved as 64 t including
the pack and 4.0 bar maximum cylinder pressure (the 6D1 reference in
tests/unit/data/fiz/sm42_v1/6d1.json). Mred adds 10 t of inertia without
increasing normal loads. End 0 is the long hood. In either direction the two
LSa-430 motors drive axles 3 and 4 under the short hood.

The flat OCV curve, resistances, time constant, protection limits, motor fit,
intermediate field steps and starting resistance sequence are test inputs.
This fixture exercises the circuit before TS8u calibration or automatic
controller tuning. The 6D compressor setting is retained. The test begins with
charged reservoirs and does not qualify continuous compressor operation.

## Reproduce

Build eu07_unit_tests and run the following in a writable output directory.
Use the path to the executable from your build.

```sh
EU07_EPA42_TRACE=1 /path/to/eu07_unit_tests --test-case='EPA42:*'
```

The tests read epa42-test.fiz directly from the source tree. No installed data,
SVN checkout, cab model or graphics are required. The optional switch writes
two semicolon-delimited files, replacing previous traces of the same name.

* epa42-drive.csv covers the manual run on level track without a wire. Driver
  commands advance one notch at a time. At 36 km/h the driver returns the
  controller to zero. Five seconds after the camshaft reaches zero the driver
  applies the FV4a service brake.
* epa42-slip.csv covers a separate first-notch start at track friction 0.06,
  compared with 0.15 for the complete run. These are track inputs to Polach,
  distinct from the constant coefficient in the static adhesion check.

Each row represents one 10 ms force calculation. Speed, distance and controller
positions apply at the beginning of the interval. Charge and energy include that
interval. Im is current through one motor. Ibat feeds all parallel motor branches.
Q1 through Q4 follow the physical sections through contactor changes. The trip
codes follow StoragePort::Trip, with zero meaning no trip. Section numbers start
at one, with zero meaning none. Motor overload is reported separately.
