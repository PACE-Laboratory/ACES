# MATLAB actuators

Pass any `aces.actuator.ActuatorModel` value object as `Actuator` to [`aces.AircraftModel`](../../CODE.md). The aircraft assigns the state block once. The caller supplies the current state and signals for each evaluation. See the [actuator equations](../../../../docs/theory/actuators.md), [notation](../../../../NOTATION.md#actuator-model), and [simulation signal flow](../../../../docs/theory/simulation.md#subsystem-interconnection-and-causality).

## Built-in models

```matlab
act = aces.actuator.FirstOrderActuator([0.5; 1]);
model = aces.AircraftModel(RigidBody=struct('NumStates', 13), Actuator=act);
x = zeros(model.NumStates, 1);
x(model.Layout.Actuator) = [0; 0.5];
states = aces.stateComponents(model, x);
v_r = [20; 0; 0];
omega_r = zeros(3,1);
u = [1; 1];
delta = model.Actuator.output(states.Actuator, v_r, omega_r, u);   % [0; 0.5]
xdot = model.Actuator.dynamics(states.Actuator, v_r, omega_r, u);  % [2; 0.5]
```

- `FirstOrderActuator(tau)` accepts a finite positive time constant in seconds or a vector of time constants, one per independent channel. `FirstOrderActuator(tau, numChannels)` repeats a scalar across channels. The read-only `Tau` column has one entry per state. The output is the current state.
- `DirectActuator(numChannels)` passes the command through. Supply a positive integer channel count, including `DirectActuator(1)` for a single channel. Its state and derivative are both `zeros(0,1)`. An omitted `Actuator` leaves the aircraft field empty. Use the explicit direct model when you need callable maps.

## Common interface

All signals are finite real `single` or `double` columns. Callers must supply the dimensions below. The maps skip input validation during evaluation. The function adapter checks both callback results.

| Value | Rows | Meaning |
| --- | --- | --- |
| `x_act`, `xdot` | `NumStates` | External state and its time derivative. A stateless model uses zero rows. |
| `v_r`, `omega_r` | 3 each | Body-frame air-relative linear and angular velocities. |
| `u`, `delta` | `NumChannels` | Command and physical configuration, with the same positive channel count. |

Call `act.dynamics(x_act, v_r, omega_r, u)` for the derivative and `act.output(x_act, v_r, omega_r, u)` for the configuration. Both maps must be deterministic. Keep all memory in the external state, including any continuous approximation of a delay. Avoid persistent updates, mutable data captured by callbacks, and random draws.

`DirectFeedthrough` defaults to `true`. In this case compute the command before the output and keep the command independent of the current actuator output to avoid an algebraic loop. Set the flag to `false` only when the output is independent of the current command. Then `act.output(x_act, v_r, omega_r)` is valid. The function adapter passes `[]` to the output callback in this case, even if the caller supplies a command. Dynamics always receive the actual command.

## Function handles

Use `FunctionActuator(numStates, numChannels, f, h, parameters)` for user-defined maps. Each handle receives the four signals in the same order as the public methods, followed by the fixed `Parameters` value (default `[]`). Here one channel has two states, position and rate.

```matlab
p = struct('frequency', 5, 'damping', 0.7);
f = @(x, v_r, omega_r, u, p) [x(2); ...
    p.frequency^2 * (u - x(1)) - 2*p.damping*p.frequency*x(2)];
h = @(x, v_r, omega_r, u, p) x(1);
act = aces.actuator.FunctionActuator(2, 1, f, h, p, DirectFeedthrough=false);
delta = act.output([0; 0], zeros(3,1), zeros(3,1));       % 0
xdot = act.dynamics([0; 0], zeros(3,1), zeros(3,1), 1);  % [0; 25]
```

## Custom value classes

Define a subclass of `aces.actuator.ActuatorModel` in a separate file on your MATLAB path. Call `obj@aces.actuator.ActuatorModel(numStates, numChannels, directFeedthrough)` in the constructor to set the three read-only properties. Store any other fixed parameters in the subclass.

Implement the two public methods `xdot = dynamics(obj, x_act, v_r, omega_r, u)` and `delta = output(obj, x_act, v_r, omega_r, u)` directly. These implement the theory's `f_act` and `h_act` maps. For an output independent of the command, allow callers to omit `u` and ignore its value when supplied. Custom classes are responsible for satisfying the signal dimensions above.

The example in `matlab/examples/RateLimitedActuator.m` limits the rate of a single channel. From `matlab/`, run the following commands to evaluate it and compare the three approaches.

```matlab
addpath('src', 'examples')
act = RateLimitedActuator(0.5, 1);
xdot = act.dynamics(0, zeros(3,1), zeros(3,1), 5);  % 1
actuatorModels
```
