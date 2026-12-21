# MATLAB aircraft model and state layout

Use `aces.AircraftModel` to store the selected subsystems and assign indices in the [simulation state](../../docs/theory/simulation.md#extended-simulation-state). The caller owns the state column `x` and evaluates the subsystem maps. See the [MATLAB quick start](../README.md#quick-start) for an example that passes signals between models.

From the `matlab/` directory, run `addpath('src')` before trying the examples in this reference.

## Aircraft composition

Pass the required `RigidBody` and any optional subsystems as named arguments. The constructor computes `model.Layout` once. The model is a value object with read-only properties, so construct a new aircraft to change the selection.

| Argument | Role in the aircraft |
| --- | --- |
| `RigidBody` | Required. The [rigid body](+aces/+rigidbody/CODE.md) occupies the first 12 rows with Euler angles or a rotation vector, 13 with a unit quaternion or 18 with a rotation matrix. Custom models supply their own `NumStates`. |
| `Environment` | The [environment](+aces/+environment/CODE.md) returns NED gravity and atmospheric density at position `s`. It is a scalar value with no state block. Any declared `NumStates` or `NumNoiseInputs` must be zero. |
| `Aerodynamics`, `Residual` | Separate nominal and residual [aerodynamic models](../../docs/theory/aerodynamics.md). |
| `Actuator` | An [actuator model](+aces/+actuator/CODE.md) provides dynamics and physical output. |
| `Estimator` | An [estimator](+aces/+estimation/CODE.md) computes the feedback vector `xhat` and estimator state derivative from `x_est`, `y_meas` and `t`. |
| `Controller` | A [controller](+aces/+control/CODE.md) provides the command and controller state derivative. Static feedback occupies no state rows. |
| `Wind` | A [wind model](+aces/+wind/CODE.md) provides drift, diffusion and generalized wind velocity. Only `NumStates` contributes to the state layout. |
| `Measurement` | A [measurement model](+aces/+measurement/CODE.md) supplies drift, diffusion and the measurement column `y_meas`. Use `Measurement="RigidBody"` to select the raw rigid-body state. |

For each state block, supply a scalar struct or value object with a finite, nonnegative integer `NumStates`. A struct containing just this field is enough to build a layout. To evaluate a subsystem, supply an object that implements its maps. The constructor checks state counts and leaves signal compatibility to the caller.

Omitting an optional subsystem or passing `[]` leaves its property empty. A stateless model also occupies zero rows, but its methods remain available. For example, a direct actuator can still return a command as its physical output.

The [subsystem examples](../README.md#subsystem-examples) compare built-in and custom models for `RigidBody`, `Environment`, `Wind`, `Actuator`, `Measurement`, `Estimator` and `Controller`.

## Subsystem factories

The factory functions live directly in the `aces` namespace. The first argument selects a built-in by name, specifies how to supply function handles or identifies a custom class by its constructor handle.

| Factory | Built-in names | Map handles, in order |
| --- | --- | --- |
| [`aces.environmentModel`](+aces/+environment/CODE.md#built-in-models) | `Environment` (default) | `"Function"`, then `h_g`, `h_rho` |
| [`aces.actuatorModel`](+aces/+actuator/CODE.md#built-in-models) | `Direct` or `DirectActuator`, `FirstOrder` or `FirstOrderActuator` | `f_act`, `h_act` |
| [`aces.measurementModel`](+aces/+measurement/CODE.md) | `RigidBody`, `Ideal`, `Stateless`, `OrnsteinUhlenbeck` or `OrnsteinUhlenbeckMeasurement` | `f_meas`, `sigma_meas`, `h_meas` |
| [`aces.estimatorModel`](+aces/+estimation/CODE.md#identity-estimator) | `Identity` or `IdentityEstimator` | `f_est`, `h_est` |
| [`aces.controllerModel`](+aces/+control/CODE.md#linear-feedback) | `LinearStateFeedback`, `LinearOutputFeedback` | `f_ctrl`, `h_ctrl` |
| [`aces.windModel`](+aces/+wind/CODE.md#built-in-models) | `Constant` or `ConstantWind`, `WindField`, `WindGrid`, `FourierWind`, `ShapingFilterWind` | `f_w`, `sigma_w`, `h_w` |

For example, compare three single-channel actuators with a 0.5 s time constant. The custom class also caps the rate at 1 per second. Change only the value of `Actuator` to switch models.

```matlab
addpath('src','examples')
f_act = @(x_act, ~, ~, u, tau) (u - x_act) / tau;
h_act = @(x_act, ~, ~, ~, ~) x_act;

builtIn = aces.actuatorModel("FirstOrder", 0.5);
byFunction = aces.actuatorModel(1, 1, f_act, h_act, 0.5);
byClass = aces.actuatorModel(@RateLimitedActuator, 0.5, 1);

body = aces.rigidbody.RigidBody(2, eye(3));
for choice = {builtIn, byFunction, byClass}
    model = aces.AircraftModel(RigidBody=body, Actuator=choice{1});
    states = aces.stateComponents(model, zeros(model.NumStates, 1));
    disp(model.Actuator.dynamics(states.Actuator, zeros(3,1), zeros(3,1), 1))  % 2, 2, then 1
end
```

**Built-in models** use the exact names in the table. After the name, pass the same positional arguments and name-value options as the concrete constructor. For example, `aces.windModel("WindField", W, grad_W, Attitude=body.Attitude)` also accepts `'Attitude', body.Attitude` for the final option. The concrete constructors remain available.

**Function handle-based models** for the environment take `"Function"` and two handles of position alone. General measurement models take the state, Wiener input and output counts followed by three handles of `(x_meas, x, t)`. Estimators take the state, measurement and feedback counts followed by two handles of `(x_est, y_meas, t)`. Capture fixed parameters in these handles.

Actuator, controller and wind models take the state count, the channel count (Wiener input count for wind), the handles in the table and an optional fixed parameter value. Actuator and wind callbacks always receive a final parameter argument, defaulting to `[]`. Controller callbacks receive that argument only when you supply it.

**Custom classes** set their own dimensions. The factory calls the supplied constructor once with the remaining arguments and checks that it returns a single instance of the appropriate subclass. If you already have an instance, pass it directly to `aces.AircraftModel`. Keep the evolving state in the simulation column for all three choices.

## Working with state columns

The layout always uses `RigidBody`, `Aerodynamics`, `Actuator`, `Estimator`, `Controller`, `Wind`, `Residual` and `Measurement` in that order. You can pass constructor arguments in any order. In this example the Euler rigid body occupies rows 1–12 and the first-order actuator occupies rows 13–14. The constant wind has an empty state column.

```matlab
model = aces.AircraftModel(Wind=aces.windModel("Constant"), ...
    Actuator=aces.actuatorModel("FirstOrder", 0.5, 2), ...
    RigidBody=aces.rigidbody.RigidBody(2, eye(3)));
layout = model.Layout;
x = zeros(model.NumStates, 1);
x(layout.Actuator) = [0.1; -0.2];
states = aces.stateComponents(model, x);
assert(isequal(layout.Actuator, 13:14))
assert(isequal(states.Actuator, [0.1; -0.2]))
assert(isequal(size(states.Wind), [0 1]))
```

- `aces.stateLayout(model)` computes the index sets. Use the stored `model.Layout` for repeated access. Each block is a row of consecutive one-based indices or `[]`. Both `layout.NumStates` and `model.NumStates` give the total length.
- Assign initial conditions in the full column, for example `x(layout.RigidBody) = x_rb`. Changes to `states` do not update `x`.
- For the built-in rigid body, `layout.RigidBody(model.RigidBody.Layout.Attitude)` gives the attitude indices in the full state. The [rigid-body layout](+aces/+rigidbody/CODE.md#state-and-loads) also provides local indices for position, velocity and angular velocity.
- `states = aces.stateComponents(model, x)` takes one real numeric column of length `model.NumStates`. Each field of the returned struct contains the corresponding state column. Stateless columns have size 0-by-1. To extract just one block, use `x(layout.Wind, :)`.

Pass `states.RigidBody` directly to `model.RigidBody.dynamics` and the [wind maps](+aces/+wind/CODE.md#common-interface). Use the same attitude representation for the rigid body and any wind calculations that decode its coordinates.

Call `y_meas = model.Measurement.output(states.Measurement, x, t)` with the full state column `x`. Pass `states.Estimator`, `y_meas` and `t` to both [estimator maps](+aces/+estimation/CODE.md#common-interface). The [controller maps](+aces/+control/CODE.md#common-interface) take `states.Controller`, the resulting feedback vector `xhat` and `t`.
