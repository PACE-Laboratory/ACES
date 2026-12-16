# ACES — MATLAB

This is the MATLAB implementation of [ACES (Aircraft Control and Estimation Simulator)](../README.md), a modular simulation framework for aircraft flight dynamics, control, and estimation. The shared framework describes the interconnection of rigid-body, environment, wind, aerodynamic, actuator, measurement, estimator, and controller models into deterministic or stochastic dynamical systems.

The MATLAB implementation is under active development. Capabilities are being introduced incrementally, and public interfaces may change before the first stable release. Not all capabilities of the Julia implementation or shared theory are currently supported. The MATLAB implementation is independent of Julia at runtime.

## Installation

The aircraft model and state utilities use base MATLAB and have been tested with R2024b. From the repository's `matlab/` directory, add the source directory to your path.

```matlab
addpath('src')
```

## Quick start

This example constructs a 37-state aircraft using structs that specify subsystem dimensions. It assembles and extracts state columns. Subsystem equations and trajectory integration are outside the current MATLAB implementation.

```matlab
block = @(n) struct('NumStates', n);
model = aces.AircraftModel( ...
    RigidBody=block(13), Aerodynamics=block(0), ...
    Actuator=block(3), Estimator=block(12), Controller=block(0), ...
    Wind=block(3), Residual=block(6), Measurement=block(0));

layout = model.Layout;
disp(layout)
assert(layout.NumStates == 37)
assert(isequal(layout.Actuator, 14:16))
assert(isequal(layout.Controller, []))

x_rb = [zeros(3,1); 1; zeros(9,1)];  % Identity quaternion, at rest
x0 = aces.initialState(model, x_rb, Actuator=[0.1; 0; 0]);
states = aces.stateComponents(model, x0);
assert(isequal(states.Actuator, x0(layout.Actuator)))
assert(isequal(states.RigidBody, x_rb))
```

See the [MATLAB implementation reference](src/CODE.md) for subsystem fields, state and noise dimensions, and input validation. For local help, run `help aces.AircraftModel` or `help aces.initialState`.

## Aircraft-specific models

Keep aircraft-specific models, datasets, and plotting in a downstream project or namespace. Pass the selected subsystem structs or value objects to `aces.AircraftModel` and manage the numeric state separately.

## Documentation

The shared [notation reference](../NOTATION.md) and [theory](../theory/) define the canonical mathematics and simulation contracts for both implementations. MATLAB-specific implementation and API documentation should describe how those contracts are realized in MATLAB, using source help comments and implementation documentation alongside the corresponding source files.

The [ACES documentation site](https://pace-laboratory.github.io/ACES/dev/) provides project documentation. During the repository transition, the published site may still reflect the previous Julia-only layout. See the shared [documentation directory](../docs/) for the applicable website build instructions.

## Testing

From `matlab/`, run the focused layout test and then the full suite.

```matlab
addpath('src')
assertSuccess(runtests('tests/TestAircraftModel.m', 'Name', '*exampleLayout'))
assertSuccess(runtests('tests'))
```

## License

ACES is distributed under the GNU General Public License, version 3. See [LICENSE](../LICENSE) for the full terms.
