# MATLAB controllers

A controller computes the command `u` from its state `x_ctrl`, the supplied feedback vector `xhat` and time `t`. Use it directly or pass it as `Controller` to [`aces.AircraftModel`](../../CODE.md). The caller supplies feedback and sends the command to the [actuator](../+actuator/CODE.md). See the [control equations](../../../../docs/theory/control.md) and [notation](../../../../NOTATION.md#control-model).

## Common interface

Call `f_ctrl = ctrl.dynamics(x_ctrl, xhat, t)` for the state derivative and `u = ctrl.output(x_ctrl, xhat, t)` for the command. Use finite real `single` or `double` values. All signal vectors are columns.

| Signal | Size | Meaning |
| --- | --- | --- |
| `x_ctrl`, `f_ctrl` | `NumStates` by 1 | External controller state and its derivative. Both are 0-by-1 for a static controller. |
| `xhat` | $p_\mathrm{est} \times 1$ | Exact or estimated feedback in the coordinates of the control law. |
| `t` | Scalar | Time in seconds. |
| `u` | `NumChannels` by 1 | Command. Match the channel count to the actuator when connecting the two. |

Supply all feedback in `xhat` in the order expected by the controller. For example, a controller designed for exact actuator-state feedback can use `xhat = states.Actuator`. Substitute an estimate with the same coordinates to evaluate the same law with imperfect feedback. See [feedback information](../../../../docs/theory/control.md#feedback-information) for when a physical output can be used.

## Linear feedback

Pass `"LinearStateFeedback"` or `"LinearOutputFeedback"` to [`aces.controllerModel`](#aces.controllerModel) followed by the gains or matrices, references and any optional measurement function.

### Static state feedback

[`LinearStateFeedback(K, u_ref, x_ref)`](#aces.control.LinearStateFeedback) applies negative feedback to the deviation of `xhat` from `x_ref`. Supply one gain row per command and one column per component of `xhat`. Choose `x_ref` in the same coordinates as `xhat`, which can cover a subset of the aircraft state. Both linear controllers accept reference rows or columns and store them as columns.

```matlab
ctrl = aces.controllerModel("LinearStateFeedback", [2 0], 0.5, [1; 2]);
model = aces.AircraftModel(RigidBody=aces.rigidbody.RigidBody(2, eye(3)), Controller=ctrl);
states = aces.stateComponents(model, zeros(model.NumStates, 1));
xhat = [2; 4];
u = model.Controller.output(states.Controller, xhat, 0);
assert(u == -1.5)
```

### Dynamic output feedback

[`LinearOutputFeedback(A_ctrl, B_ctrl, C_ctrl, D_ctrl, u_ref, y_ref)`](#aces.control.LinearOutputFeedback) uses `xhat` as its feedback signal `y` by default. The square matrix `A_ctrl` determines the number of controller states. The lengths of `u_ref` and `y_ref` determine the command dimension and the selected output dimension, respectively.

| Matrix | Rows | Columns |
| --- | --- | --- |
| `A_ctrl` | $n_\mathrm{ctrl}$ | $n_\mathrm{ctrl}$ |
| `B_ctrl` | $n_\mathrm{ctrl}$ | $n_y$ |
| `C_ctrl` | $p_\mathrm{ctrl}$ | $n_\mathrm{ctrl}$ |
| `D_ctrl` | $p_\mathrm{ctrl}$ | $n_y$ |

Pass a final function handle `measurement(xhat, t)` to select an output column `y`. The controller subtracts the fixed `y_ref` from `y`, so supply `y_ref` in the selected output coordinates. This function runs independently in `dynamics` and `output`. It operates on the feedback already available to the controller. Here it selects the second component of `xhat`.

```matlab
measure = @(xhat, ~) xhat(2);
ctrl = aces.controllerModel("LinearOutputFeedback", -1, 2, 3, 4, 0.5, 1, measure);
x_ctrl = 2;
xhat = [0; 3];
f_ctrl = ctrl.dynamics(x_ctrl, xhat, 0);
u = ctrl.output(x_ctrl, xhat, 0);
assert(f_ctrl == 2 && u == 14.5)
```

## Function handles and custom classes

[`aces.controllerModel(numStates, numChannels, f_ctrl, h_ctrl, parameters)`](#aces.controllerModel) returns a [`FunctionController`](#aces.control.FunctionController). Supply a nonnegative integer state count and a positive integer command count. Omit `parameters` to call both handles with `(x_ctrl, xhat, t)`. Supplying a fifth argument, even `[]`, changes both calls to `(x_ctrl, xhat, t, parameters)`. The adapter checks the derivative and command columns. For a static law, return the empty state column from `f_ctrl`.

```matlab
f_ctrl = @(x_ctrl, ~, ~, ~) x_ctrl;
h_ctrl = @(~, xhat, ~, limit) max(-limit, min(limit, -2*xhat));
ctrl = aces.controllerModel(0, 1, f_ctrl, h_ctrl, 0.5);
assert(ctrl.output(zeros(0,1), 2, 0) == -0.5)
```

For a custom value class, subclass [`aces.control.ControllerModel`](#aces.control.ControllerModel), call `obj@aces.control.ControllerModel(numStates, numChannels)` in the constructor and implement `f_ctrl = dynamics(obj, x_ctrl, xhat, t)` and `u = output(obj, x_ctrl, xhat, t)`. Keep evolving state in `x_ctrl`. Repeated evaluations with identical inputs must give identical results.

Pass the constructor handle and its arguments to [`aces.controllerModel`](#aces.controllerModel). The [`ControllerModels` example](../../../README.md#matlab-model-classes) uses `CommandLimiter` to clip the command and delegate the state derivative to the wrapped controller. Here it implements the same limit as the callbacks above.

```matlab
addpath('src','examples')
linear = aces.controllerModel("LinearStateFeedback", 2, 0, 0);
ctrl = aces.controllerModel(@CommandLimiter, linear, 0.5);
assert(ctrl.output(zeros(0,1), 2, 0) == -0.5)
```

## API reference

::: +aces.controllerModel
    handler: matlab
    options:
      heading_level: 3
      show_root_heading: true
      show_signature: true
      show_source: false

::: +aces.control
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      filters: ["!^(dynamics|output)$"]
      merge_constructor_into_class: true
      show_signature: true
      show_source: false
