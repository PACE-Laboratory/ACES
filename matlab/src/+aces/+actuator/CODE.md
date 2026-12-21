# MATLAB actuators

An actuator converts the command `u` into a physical configuration `delta` and returns the derivative `f_act` of its state `x_act`. Use it directly or pass it as `Actuator` to [`aces.AircraftModel`](../../CODE.md). See the [actuator equations](../../../../docs/theory/actuators.md) and [notation](../../../../NOTATION.md#actuator-model).

## Built-in models

Pass `"Direct"` or `"FirstOrder"` to [`aces.actuatorModel`](#aces.actuatorModel) followed by the constructor arguments. For a built-in that takes one value, `aces.actuatorModel(Direct=2)` is equivalent to `aces.actuatorModel("Direct", 2)`.

Use [`DirectActuator(numChannels)`](#aces.actuator.DirectActuator) for immediate response. It returns `u` unchanged and uses `zeros(0,1)` for both the state and its derivative.

Use [`FirstOrderActuator(tau)`](#aces.actuator.FirstOrderActuator) for one state per channel. Supply a vector of positive, finite time constants in seconds or use `FirstOrderActuator(tau, numChannels)` to share a scalar time constant. The output is the current state. Here the two channels approach the same command at different rates.

```matlab
act = aces.actuatorModel("FirstOrder", [0.5; 1]);
model = aces.AircraftModel(RigidBody=aces.rigidbody.RigidBody(2, eye(3)), Actuator=act);
x = zeros(model.NumStates, 1);
x(model.Layout.Actuator) = [0; 0.5];
states = aces.stateComponents(model, x);
v_r = [20; 0; 0];
omega_r = zeros(3,1);
u = [1; 1];
delta = model.Actuator.output(states.Actuator, v_r, omega_r, u);   % [0; 0.5]
f_act = model.Actuator.dynamics(states.Actuator, v_r, omega_r, u);  % [2; 0.5]
```

## Common interface

All signals are finite real `single` or `double` columns. The built-in maps rely on callers to supply correctly shaped inputs. The function adapter checks both callback results.

| Value | Rows | Meaning |
| --- | --- | --- |
| `x_act`, `f_act` | `NumStates` | External state and its time derivative. A stateless model uses zero rows. |
| `v_r`, `omega_r` | 3 each | Body-frame air-relative velocity (m/s) and apparent angular velocity (rad/s) from the [wind triangle](../+wind/CODE.md#air-relative-velocities). |
| `u`, `delta` | `NumChannels` | Command and physical configuration, with the same positive channel count. |

Call `act.dynamics(x_act, v_r, omega_r, u)` for the derivative and `act.output(x_act, v_r, omega_r, u)` for the configuration. Both maps must be deterministic. Keep all memory in the external state, including any continuous approximation of a delay. Avoid persistent updates, mutable data captured by callbacks, and random draws.

Always pass all four inputs. A model can ignore `u` when the current configuration depends only on its state. If `delta` depends directly on `u`, feeding that same configuration back to compute `u` creates an [algebraic loop](../../../../docs/theory/simulation.md#subsystem-interconnection-and-causality).

## Function handles

[`aces.actuatorModel(numStates, numChannels, f_act, h_act, parameters)`](#aces.actuatorModel) returns a [`FunctionActuator`](#aces.actuator.FunctionActuator). Supply a nonnegative integer state count and a positive integer channel count. Both callbacks receive `(x_act, v_r, omega_r, u, parameters)`. If you omit `parameters`, the adapter passes `[]` as the fifth argument.

Here one channel has two states, position and rate. The callbacks ignore the air-relative velocities.

```matlab
p = struct('frequency', 5, 'damping', 0.7);
f_act = @(x_act, ~, ~, u, p) [x_act(2); ...
    p.frequency^2 * (u - x_act(1)) - 2*p.damping*p.frequency*x_act(2)];
h_act = @(x_act, ~, ~, ~, ~) x_act(1);
act = aces.actuatorModel(2, 1, f_act, h_act, p);
delta = act.output([0; 0], zeros(3,1), zeros(3,1), 1);    % 0
assert(isequal(act.dynamics([0; 0], zeros(3,1), zeros(3,1), 1), [0; 25]))
```

## Custom value classes

Define a subclass of [`aces.actuator.ActuatorModel`](#aces.actuator.ActuatorModel) in a separate file on your MATLAB path. The base class defines the read-only dimensions `NumStates` and `NumChannels`. Store any other fixed parameters in the subclass.

Implement the two public methods `f_act = dynamics(obj, x_act, v_r, omega_r, u)` and `delta = output(obj, x_act, v_r, omega_r, u)` directly. Use `~` for each unused input to preserve the argument order. Call `obj@aces.actuator.ActuatorModel(numStates, numChannels)` in the constructor.

Pass the constructor handle to [`aces.actuatorModel`](#aces.actuatorModel) followed by the constructor arguments. The example in `matlab/examples/RateLimitedActuator.m` takes a time constant and a rate limit for one channel.

```matlab
addpath('src', 'examples')
act = aces.actuatorModel(@RateLimitedActuator, 0.5, 1);
f_act = act.dynamics(0, zeros(3,1), zeros(3,1), 5);  % 1
ActuatorModels
```

## API reference

::: +aces.actuatorModel
    handler: matlab
    options:
      heading_level: 3
      show_root_heading: true
      show_signature: true
      show_source: false

::: +aces.actuator
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      filters: ["!^(dynamics|output)$"]
      merge_constructor_into_class: true
      show_signature: true
      show_source: false
