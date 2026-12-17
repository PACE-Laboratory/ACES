# ACES — MATLAB

This is the MATLAB implementation of [ACES (Aircraft Control and Estimation Simulator)](../README.md), a modular simulation framework for aircraft flight dynamics, control, and estimation. The shared framework describes the interconnection of rigid-body, environment, wind, aerodynamic, actuator, measurement, estimator, and controller models into deterministic or stochastic dynamical systems.

The MATLAB implementation is under active development. Capabilities are being introduced incrementally, and public interfaces may change before the first stable release. Not all capabilities of the Julia implementation or shared theory are currently supported. The MATLAB implementation is independent of Julia at runtime.

## Installation

The aircraft model and state utilities use base MATLAB and have been tested with R2024b. From the repository's `matlab/` directory, add the source directory to your path.

```matlab
addpath('src')
```

## Quick start

This example evaluates a 12-state [rigid body](src/+aces/+rigidbody/CODE.md) with the default Euler angles and three first-order actuator channels. The aircraft starts level, flying north at 20 m/s with a 4 m/s tailwind. The applied force balances gravity.

```matlab
model = aces.AircraftModel( ...
    RigidBody=aces.rigidbody.RigidBody(2, diag([1 2 3])), ...
    Actuator=aces.actuator.FirstOrderActuator(0.5, 3), ...
    Wind=aces.wind.ConstantWind([4; 0; 0]));

layout = model.Layout;
assert(layout.NumStates == 15)
assert(isequal(layout.Actuator, 13:15))

x0 = zeros(layout.NumStates, 1);
x0(layout.RigidBody) = [zeros(6,1); 20; 0; 0; zeros(3,1)];  % [s; Theta; v; omega]
x0(layout.Actuator) = [0.1; 0; 0];
states = aces.stateComponents(model, x0);

state = model.RigidBody.stateView(states.RigidBody);
w_gen = model.Wind.output(states.Wind, state, 0);
[v_r, omega_r] = aces.wind.windTriangle(state, w_gen);
assert(isequal(v_r, [16; 0; 0]))

g = [0; 0; 9.81];
F = [0; 0; -19.62];
M = zeros(3,1);
xdot_rb = model.RigidBody.dynamics(states.RigidBody, F, M, g);
assert(isequal(xdot_rb, [20; zeros(11,1)]))

u = [0.2; 0; 0];
delta = model.Actuator.output(states.Actuator, v_r, omega_r, u);
xdot = model.Actuator.dynamics(states.Actuator, v_r, omega_r, u);
assert(isequal(delta, [0.1; 0; 0]))
assert(isequal(xdot, [0.2; 0; 0]))
```

For a 13-state rigid body, use `Attitude=aces.rigidbody.UnitQuaternion()` and initialize the attitude with a scalar-first unit quaternion. For 18 states, use `Attitude=aces.rigidbody.RotationMatrix()` and initialize the attitude with `R_IB(:)`. See [attitude conversions](src/+aces/+rigidbody/CODE.md#attitude-conversions) for examples.

The [SO(3) utilities](src/+aces/+so3/CODE.md) provide the hat and vee maps, rotation-vector exponential and logarithm, and left and right Jacobians and their inverses.

See the [MATLAB implementation reference](src/CODE.md) for subsystem fields, state dimensions, and input validation. For local help, run `help aces.AircraftModel` or `help aces.stateComponents`.

## Aircraft-specific models

Keep aircraft-specific models, datasets, and plotting in a downstream project or namespace. The [wind reference](src/+aces/+wind/CODE.md) and [actuator reference](src/+aces/+actuator/CODE.md) show how to use built-in models, supply functions or define a custom class. Run `addpath('examples')` and then `windModels` or `actuatorModels` to compare the three approaches.

## Documentation

The shared [notation reference](../NOTATION.md), [simulation theory](../docs/theory/simulation.md), and [model design](../docs/design/architecture.md) describe the framework. The [MATLAB implementation reference](src/CODE.md) and MATLAB help document the available interfaces.

See the [ACES documentation site](https://pace-laboratory.github.io/ACES/) or the [local build instructions](../README.md#documentation).

## Testing

From `matlab/`, run the focused tests and then the full suite.

```matlab
addpath('src')
assertSuccess(runtests('tests/TestSO3.m'))
assertSuccess(runtests('tests/TestRigidBody.m'))
assertSuccess(runtests('tests/TestWind.m'))
assertSuccess(runtests('tests/TestActuators.m'))
assertSuccess(runtests('tests/TestAircraftModel.m', 'Name', '*exampleLayout'))
assertSuccess(runtests('tests'))
```

## License

ACES is distributed under the BSD 3-Clause license. See [LICENSE](../LICENSE) for the full terms.
