# Julia Code: Actuators

This page documents ideal, first-order, and custom actuator models. See the [actuator theory](../../../../docs/theory/actuators.md) for the equations.

The model types are exported. The evaluation and extension interfaces `actuator_direct_feedthrough`, `f_act`, and `h_act` are public but unexported; use `ACES.` qualification or import individual names explicitly.

## Selecting Actuator Behavior

There are three common configurations:

```julia
# No actuator state; core applies δ = u.
actuator = nothing

# Explicit stateless actuator model with δ = u.
actuator = DirectActuator()

# One or more first-order channels with δ = x_act.
actuator = FirstOrderActuator(0.1, 4)
```

`nothing` and `DirectActuator()` both give `δ = u`. Every controller receives its feedback through the estimator output `xhat`. The [controller interface](../control/CODE.md#defining-a-custom-controller) describes how to supply actuator-state feedback.

## Defining a Custom Actuator Model

```julia
struct MyActuator <: ACES.AbstractActuatorModel
    # actuator parameters
end

ACES.state_dimension(model::MyActuator) = n_act
ACES.actuator_direct_feedthrough(model::MyActuator) = false
ACES.f_act(model::MyActuator, x_act, v_r, ω_r, u) = ...
ACES.h_act(model::MyActuator, x_act, v_r, ω_r, u) = ...
```

`f_act` returns an `n_act`-vector and `h_act` returns the physical actuator configuration `δ`. The default direct-feedthrough trait is `true`. Return `false` only when `h_act` can be evaluated without inspecting the current `u`; ACES enforces this assumption with an unavailable-signal sentinel.

## Model Types and Causality Trait

| Interface | Purpose |
| --- | --- |
| `ACES.AbstractActuatorModel` | Abstract interface for actuator models. |
| `ACES.DirectActuator` | Ideal actuator model with no state and direct feedthrough `δ = u`. |
| `ACES.FirstOrderActuator` | Independent first-order actuator channels with positive time constants. |
| `ACES.actuator_direct_feedthrough` | Return `true` when `h_act` depends on the current control input `u`. |

## Actuator Interface

| Interface | Purpose |
| --- | --- |
| `ACES.f_act` | Evaluate actuator state drift `f_act`. |
| `ACES.h_act` | Evaluate physical actuator output `h_act`. |
