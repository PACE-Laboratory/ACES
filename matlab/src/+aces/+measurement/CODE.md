# MATLAB measurement models

A measurement model produces the column `y_meas` consumed by the [estimator](../+estimation/CODE.md). It defines each entry's order, units and frame, including any signals the estimator treats as known inputs. See the [measurement equations](../../../../docs/theory/measurement.md#measurement-model) and [notation](../../../../NOTATION.md#measurement-model).

## Common interface

Use `aces.measurementModel` to construct a model and pass it as `Measurement` to [`aces.AircraftModel`](../../CODE.md#aircraft-composition). Each map takes `(x_meas, x, t)`. Supply the measurement state block `states.Measurement`, the complete [simulation state column](../../../../docs/theory/simulation.md#extended-simulation-state) `x` including that block, and nonnegative time `t` in seconds. Use finite real `single` or `double` values.

| Call | Result size |
| --- | --- |
| `f_meas = sensor.drift(x_meas, x, t)` | `NumStates` by 1 |
| `sigma_meas = sensor.diffusion(x_meas, x, t)` | `NumStates` by `NumNoiseInputs` |
| `y_meas = sensor.output(x_meas, x, t)` | `NumOutputs` by 1 |

Only `NumStates` contributes to the aircraft state layout. Match `NumOutputs` to the estimator's `NumMeasurements`. Use the same `y_meas` for both estimator maps. Keep evolving sensor errors in `x_meas`. The solver supplies Wiener increments outside the maps, so drift, diffusion and output must each return repeatable results for fixed inputs.

## Stateless measurements

Stateless models use a 0-by-1 state and drift and a 0-by-0 diffusion matrix. The factory implements these choices with [`FunctionMeasurement`](#aces.measurement.FunctionMeasurement).

- `Measurement="RigidBody"` in the aircraft constructor selects the [raw rigid-body coordinates](../../../../docs/theory/measurement.md#rigid-body-state-measurement-model) for that aircraft, preserving its attitude representation. For standalone use, call `aces.measurementModel("RigidBody", body)` with the same rigid body.
- `aces.measurementModel("Stateless", numOutputs, h_meas)` calls `h_meas(x_meas, x, t)` to select or compute any deterministic measurement column. See the [velocity example](../../../README.md#quick-start).
- `aces.measurementModel("Ideal", n_x, exogenous)` returns the [ideal measurement](../../../../docs/theory/measurement.md#ideal-measurement-model) with `n_x + 12` entries. Supply the full state length and a callback `exogenous(x_meas, x, t)` returning the 12-by-1 column `[w_gen; y_res]`. Both outputs must be available before the current command to [avoid an algebraic loop](../../../../docs/theory/simulation.md#subsystem-interconnection-and-causality).

For example, a constant wind and a zero force and moment residual contribute twelve entries even when the rigid body is the only subsystem with states.

```matlab
body = aces.rigidbody.RigidBody(2, eye(3));
wind = aces.windModel("Constant", [4; 0; 0]);
n_x = body.NumStates;
exogenous = @(~, x, t) [wind.output(zeros(0,1), x(1:body.NumStates), t); zeros(6,1)];
sensor = aces.measurementModel("Ideal", n_x, exogenous);
model = aces.AircraftModel(RigidBody=body, Wind=wind, Measurement=sensor);
x = zeros(model.NumStates, 1);
states = aces.stateComponents(model, x);
y_meas = model.Measurement.output(states.Measurement, x, 0);
assert(isequal(y_meas, [x; 4; zeros(11,1)]))
```

## Colored measurement error

`aces.measurementModel("OrnsteinUhlenbeck", tau, sqrt_R, nominal)` adds the error column `x_meas` to `nominal(x_meas, x, t)`. Supply a positive correlation time `tau` in seconds and a factor `sqrt_R` of the noise intensity. The factor can be rectangular. Its rows determine the number of states and readings, and its columns determine the number of Wiener inputs. Each row corresponds to one entry of the nominal reading. This model implements the colored error term in the [gyroscope example](../../../../docs/theory/measurement.md#example-exact-and-measured-angular-velocity). Run [`MeasurementModels`](../../../README.md#matlab-model-classes) to compare exact and disturbed readings.

## Function handles and custom classes

`aces.measurementModel(numStates, numNoiseInputs, numOutputs, f_meas, sigma_meas, h_meas)` takes three nonnegative integer dimensions and three handles of `(x_meas, x, t)`. Capture fixed parameters in the handles. For deterministic dynamics set `numNoiseInputs` to zero and return `zeros(numStates,0)` from `sigma_meas`.

For example, a gyroscope with both random-walk bias and colored error uses six states for three readings. The first three states hold bias in rad/s and the last three hold colored error in rad/s. The two blocks have independent Wiener inputs.

```matlab
body = aces.rigidbody.RigidBody(2, eye(3));
rates = body.Layout.AngularVelocity;
tau = 0.5;
sqrt_Q = 0.001*eye(3);
sqrt_R = 0.01*eye(3);
f_meas = @(x_meas, ~, ~) [zeros(3,1); -x_meas(4:6)/tau];
sigma_meas = @(~, ~, ~) blkdiag(sqrt_Q, sqrt_R/tau);
h_meas = @(x_meas, x, ~) x(rates) + x_meas(1:3) + x_meas(4:6);
sensor = aces.measurementModel(6, 6, 3, f_meas, sigma_meas, h_meas);
model = aces.AircraftModel(RigidBody=body, Measurement=sensor);
x = zeros(model.NumStates, 1);
x(model.Layout.Measurement) = [0.01; 0; 0; 0; 0; -0.02];
states = aces.stateComponents(model, x);
y_meas = sensor.output(states.Measurement, x, 0);
assert(isequal(y_meas, [0.01; 0; -0.02]))
```

For a custom value class, subclass [`aces.measurement.MeasurementModel`](#aces.measurement.MeasurementModel). Call `obj@aces.measurement.MeasurementModel(numStates, numNoiseInputs, numOutputs)` in the constructor and implement the three maps above. Supply the instance directly to the aircraft or pass its constructor handle and arguments to `aces.measurementModel`.

## API reference

::: +aces.measurementModel
    handler: matlab
    options:
      heading_level: 3
      show_root_heading: true
      show_signature: true
      show_source: false

::: +aces.measurement
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      filters: ["!^(drift|diffusion|output|checkInputs|checkOutput)$"]
      merge_constructor_into_class: true
      show_signature: true
      show_source: false
