# Julia Code: Estimation

The [estimator](../../../../docs/theory/estimation.md) uses its own state, the vector `y_meas` from the [measurement model](../measurement/CODE.md) and time to produce the feedback vector `xhat` for the [controller](../control/CODE.md).

## Built-In Estimators

`IdentityEstimator` returns a copy of the measurement output. For general continuous-time estimators, `FunctionEstimator` accepts state dimension, drift, and output callables.

```julia
estimator = FunctionEstimator(
    n_est,
    (x_est, y_meas, t) -> estimator_drift(x_est, y_meas, t),
    (x_est, y_meas, t) -> estimator_output(x_est, y_meas, t),
)
```

Known inputs belong in `y_meas`. For example, an attitude estimator can use `y_meas[1:3]` for angular velocity and `y_meas[4:6]` for magnetometer readings. The measurement model can switch from exact angular velocity to a simulated gyroscope while preserving the order, units and frames of the six entries.

### Feedback with constant wind

With `IdealMeasurement()`, the identity estimator passes the full state, generalized wind and aerodynamic residuals to the controller.

```julia
wind = ConstantWind([5.0, -2.0, 0.5])
measurement = IdealMeasurement()
estimator = IdentityEstimator()
```

To pass only the [simulation state](../../../../docs/theory/simulation.md#extended-simulation-state) to the controller, use `FunctionEstimator` to omit the final twelve entries.

```julia
estimator = FunctionEstimator(
    0,
    (x_est, y_meas, t) -> empty_state(eltype(x_est)),
    (x_est, y_meas, t) -> y_meas[1:end-12],
)
```

## Defining Custom Estimators

Subtype `AbstractEstimator` and implement `state_dimension`, `ACES.f_est` and `ACES.h_est`. Both maps take `(model, x_est, y_meas, t)`. Treat input vectors as read-only because they may be views into the simulation state.

To migrate an estimator, remove the separate `x` argument from both `ACES.f_est` and `ACES.h_est` methods or both `FunctionEstimator` callbacks. Move any selection of state components or derived signals into the measurement model. Read the selected values from `y_meas` in the estimator.

## Estimator Models and Interface

| Interface | Purpose |
| --- | --- |
| `ACES.AbstractEstimator` | Abstract interface for state estimators. |
| `ACES.IdentityEstimator` | Estimator that directly reports the current measurement. |
| `ACES.FunctionEstimator` | General estimator with user-supplied callables `f(x_est, y_meas, t)` and `h(x_est, y_meas, t)`. |
| `ACES.f_est` | Return a derivative vector of length `n_est`. |
| `ACES.h_est` | Return the feedback vector `xhat` of length `p_est`. |
