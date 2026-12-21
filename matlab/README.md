# ACES — MATLAB

This is the MATLAB implementation of [ACES (Aircraft Control and Estimation Simulator)](../README.md), a modular simulation framework for aircraft flight dynamics, control, and estimation. The shared framework describes the interconnection of rigid-body, environment, wind, aerodynamic, actuator, measurement, estimator, and controller models into deterministic or stochastic dynamical systems.

The MATLAB implementation is under active development. Capabilities are being introduced incrementally, and public interfaces may change before the first stable release. Not all capabilities of the Julia implementation or shared theory are currently supported. The MATLAB implementation is independent of Julia at runtime.

## Installation

The aircraft model and state utilities use base MATLAB and have been tested with R2024b. From the repository's `matlab/` directory, add the source directory to your path.

```matlab
addpath('src')
```

## Quick start

This example evaluates a 12-state [rigid body](src/+aces/+rigidbody/CODE.md) with the default Euler angles. The aircraft starts level, flying north at 20 m/s with a 4 m/s tailwind. The applied force balances gravity from the [environment](src/+aces/+environment/CODE.md). A [velocity measurement](src/+aces/+measurement/CODE.md#stateless-measurements) has a fixed forward error of −2 m/s. An [identity estimator](src/+aces/+estimation/CODE.md#identity-estimator) passes a measured forward speed of 18 m/s to a [static controller](src/+aces/+control/CODE.md) that commands three first-order actuator channels.

```matlab
body = aces.rigidbody.RigidBody(2, diag([1 2 3]));
h_meas = @(~, x, ~) x(body.Layout.Velocity) + [-2; 0; 0];
model = aces.AircraftModel( ...
    RigidBody=body, ...
    Environment=aces.environmentModel(), ...
    Actuator=aces.actuatorModel("FirstOrder", 0.5, 3), ...
    Measurement=aces.measurementModel("Stateless", 3, h_meas), ...
    Estimator=aces.estimatorModel("Identity", 3), ...
    Controller=aces.controllerModel("LinearStateFeedback", ...
        0.1*eye(3), zeros(3,1), [20; 0; 0]), ...
    Wind=aces.windModel("Constant", [4; 0; 0]));

layout = model.Layout;
assert(layout.NumStates == 15)
assert(isequal(layout.Actuator, 13:15))

x0 = zeros(layout.NumStates, 1);
x0(layout.RigidBody) = [zeros(6,1); 20; 0; 0; zeros(3,1)];  % [s; Theta; v; omega]
x0(layout.Actuator) = [0.1; 0; 0];
states = aces.stateComponents(model, x0);

x_rb = states.RigidBody;
w_gen = model.Wind.output(states.Wind, x_rb, 0);
[v_r, omega_r] = aces.wind.windTriangle(x_rb, w_gen, Attitude=model.RigidBody.Attitude);
assert(isequal(v_r, [16; 0; 0]))

s = x_rb(model.RigidBody.Layout.Position);
[g, rho] = model.Environment.output(s);
assert(rho == 1.225)
F = [0; 0; -19.62];
M = zeros(3,1);
f_rb = model.RigidBody.dynamics(states.RigidBody, F, M, g);
assert(isequal(f_rb, [20; zeros(11,1)]))

y_meas = model.Measurement.output(states.Measurement, x0, 0);
assert(isequal(y_meas, [18; 0; 0]))
xhat = model.Estimator.output(states.Estimator, y_meas, 0);
u = model.Controller.output(states.Controller, xhat, 0);
assert(isequal(u, [0.2; 0; 0]))
delta = model.Actuator.output(states.Actuator, v_r, omega_r, u);
f_act = model.Actuator.dynamics(states.Actuator, v_r, omega_r, u);
assert(isequal(delta, [0.1; 0; 0]))
assert(isequal(f_act, [0.2; 0; 0]))
```

For a 12-state rigid body with rotation-vector coordinates, use `Attitude=aces.rigidbody.RotationVectorAttitude()`. For a 13-state rigid body, use `Attitude=aces.rigidbody.UnitQuaternion()` and initialize the attitude with a scalar-first unit quaternion. For 18 states, use `Attitude=aces.rigidbody.RotationMatrix()` and initialize the attitude with `R_IB(:)`. See [attitude conversions](src/+aces/+rigidbody/CODE.md#attitude-conversions) for examples.

The [SO(3) utilities](src/+aces/+so3/CODE.md) provide the hat and vee maps, rotation-vector exponential and logarithm, and left and right Jacobians and their inverses.

See the [MATLAB implementation reference](src/CODE.md) for subsystem fields, state dimensions, and input validation. For local help, run `help aces.AircraftModel` or `help aces.stateComponents`.

## Choosing a subsystem

Use `aces.actuatorModel`, `aces.measurementModel`, `aces.estimatorModel`, `aces.controllerModel` or `aces.windModel` to construct a subsystem. The first argument selects how to build the model. Pass the result directly to `aces.AircraftModel`.

| Model type | Factory arguments | Actuator example |
| --- | --- | --- |
| Built-in | Model name followed by its constructor arguments | `aces.actuatorModel("FirstOrder", 0.5)` |
| Function handle-based | Model dimensions, one handle per map and any supported fixed parameters | `aces.actuatorModel(1, 1, f_act, h_act, 0.5)` |
| Class definition | Constructor handle for your subclass followed by its arguments | `aces.actuatorModel(@RateLimitedActuator, 0.5, 1)` |

See [subsystem factories](src/CODE.md#subsystem-factories) for a worked comparison. Use [`aces.environmentModel()`](src/+aces/+environment/CODE.md) for uniform gravity and constant density. The environment takes no state or channel counts. Construct [`RigidBody`](src/+aces/+rigidbody/CODE.md) directly and choose its attitude representation separately.

## Subsystem examples

From `matlab/`, add both directories to the path and run an example by name.

```matlab
addpath('src','examples')
RigidBodyModels
```

Each script below compares choices for one argument to [`aces.AircraftModel`](src/CODE.md#aircraft-composition). Use `edit RigidBodyModels` to open the file in `matlab/examples/`, or substitute another name from the table.

### MATLAB model classes

| Example | What to compare |
| --- | --- |
| `RigidBodyModels` | [Euler angles, unit quaternion, rotation matrix and rotation vector](src/+aces/+rigidbody/CODE.md#attitude-conversions) for the same flight |
| `EnvironmentModels` | [Constant, exponential and NASA Glenn atmospheres](src/+aces/+environment/CODE.md#built-in-models) and a density field that also varies with north position |
| `windModels` | [Constant wind, prescribed fields, grids, Fourier fits and a shaping filter](src/+aces/+wind/CODE.md#built-in-models), plus a gust defined with handles or a class |
| `ActuatorModels` | [Direct and first-order actuators](src/+aces/+actuator/CODE.md#built-in-models), shared and per-channel time constants, function handles and a rate-limited class |
| `MeasurementModels` | [Exact body rates and gyroscope readings with colored error](src/+aces/+measurement/CODE.md#colored-measurement-error) supplied to the same identity estimator |
| `EstimatorModels` | [Passing through, selecting and filtering](src/+aces/+estimation/CODE.md) components of the same velocity measurement |
| `ControllerModels` | [Static and dynamic feedback](src/+aces/+control/CODE.md#linear-feedback), selection of a feedback component and command limiting with handles or a wrapper class |

Run [`compareWindFields`](src/+aces/+wind/CODE.md#comparing-grid-interpolation-and-fourier-fits) to plot wind velocities and spatial gradients from the same grid at several Fourier mode counts.

### Aircraft-specific models

Keep aircraft-specific models, datasets, and plotting in a downstream project or namespace. See the [environment](src/+aces/+environment/CODE.md), [wind](src/+aces/+wind/CODE.md), [actuator](src/+aces/+actuator/CODE.md), [measurement](src/+aces/+measurement/CODE.md), [estimator](src/+aces/+estimation/CODE.md) and [controller](src/+aces/+control/CODE.md) references for callback signatures and how to define a custom class.

## Documentation

The shared [notation reference](../NOTATION.md), [simulation theory](../docs/theory/simulation.md), and [model design](../docs/design/architecture.md) describe the framework. The [MATLAB implementation reference](src/CODE.md) and MATLAB help document the available interfaces.

See the [ACES documentation site](https://pace-laboratory.github.io/ACES/) or the [local build instructions](../README.md#documentation).

## Testing

From `matlab/`, run the focused tests and then the full suite.

```matlab
addpath('src')
assertSuccess(runtests('tests/TestSO3.m'))
assertSuccess(runtests('tests/TestRigidBody.m'))
assertSuccess(runtests('tests/TestEnvironment.m'))
assertSuccess(runtests('tests/TestWind.m'))
assertSuccess(runtests('tests/TestActuators.m'))
assertSuccess(runtests('tests/TestMeasurements.m'))
assertSuccess(runtests('tests/TestEstimators.m'))
assertSuccess(runtests('tests/TestControllers.m'))
assertSuccess(runtests('tests/TestAircraftModel.m', 'Name', '*exampleLayout'))
assertSuccess(runtests('tests/TestSubsystemExamples.m'))
assertSuccess(runtests('tests'))
```

## License

ACES is distributed under the BSD 3-Clause license. See [LICENSE](../LICENSE) for the full terms.
