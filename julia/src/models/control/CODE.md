# Julia Code: Control

This page documents static, dynamic, and function-defined controllers. See the [control theory](../../../../docs/theory/control.md) for the controller equations and the [simulation signal-flow diagram](../../../../docs/theory/simulation.md#subsystem-interconnection-and-causality) for the connections between subsystems.

The model types are exported. The evaluation and extension interfaces `f_ctrl` and `h_ctrl` are public but unexported; use `ACES.` qualification or import individual names explicitly.

Call `ACES.f_ctrl(model, x_ctrl, xhat, t)` for the state derivative and `ACES.h_ctrl(model, x_ctrl, xhat, t)` for the command. The controller state `x_ctrl` has length `state_dimension(model)`. Use `empty_state()` for a static controller. The estimator supplies all feedback in the vector `xhat`.

## Built-In Controllers

`LinearStateFeedback` is stateless and acts on the estimator output:

```julia
controller = LinearStateFeedback(K, u_ref, x_ref)
```

`LinearOutputFeedback` carries a dynamic controller state. Its optional `measurement` callback maps `(xhat, t)` to the feedback quantity used by the state-space controller:

```julia
controller = LinearOutputFeedback(
    A_ctrl,
    B_ctrl,
    C_ctrl,
    D_ctrl,
    u_ref,
    y_ref;
    measurement=(xhat, t) -> xhat,
)
```

`FunctionController` supports an arbitrary continuous-time controller without defining a new Julia type. This example filters a single feedback quantity.

```julia
controller = FunctionController(
    1,
    (x_ctrl, xhat, t) -> xhat - x_ctrl,
    (x_ctrl, xhat, t) -> -x_ctrl,
)
```

## Defining a Custom Controller

A custom controller subtypes `AbstractController` and implements `state_dimension`, `f_ctrl` and `h_ctrl`. Use the same arguments as the built-in models. Return vectors from both maps.

To migrate an existing controller, remove the separate `x_rb`, `δ` and `ϖ` arguments from both maps and from any `measurement` callback. Select the required information in the [measurement and estimator models](../estimation/CODE.md). For example, `IdealMeasurement(:rigid_body)` with `IdentityEstimator()` supplies the exact rigid-body state as `xhat`. For actuator-state feedback, select the corresponding state rows in an ideal measurement or supply estimates of those coordinates. See [feedback information](../../../../docs/theory/control.md#feedback-information) for the causality restriction on physical outputs.

## Controller Models

| Interface | Purpose |
| --- | --- |
| `ACES.AbstractController` | Abstract interface for feedback controllers. |
| `ACES.LinearStateFeedback` | Linear static feedback `u = u_ref - K*(xhat - x_ref)`. |
| `ACES.LinearOutputFeedback` | Linear dynamic output-feedback controller. |
| `ACES.FunctionController` | General controller defined by user-supplied dynamics and output callables. |

## Controller Interface

| Interface | Purpose |
| --- | --- |
| `ACES.f_ctrl` | Evaluate controller state drift `f_ctrl`. |
| `ACES.h_ctrl` | Evaluate control input `h_ctrl`. |
