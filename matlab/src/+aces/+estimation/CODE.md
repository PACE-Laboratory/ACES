# MATLAB estimators

An estimator uses the supplied [measurement vector](../../../../docs/theory/measurement.md#measurement-model) to compute the feedback `xhat` for a [controller](../+control/CODE.md). Use the estimator directly or pass it as `Estimator` to [`aces.AircraftModel`](../../CODE.md#aircraft-composition). See the [estimator equations](../../../../docs/theory/estimation.md#state-estimator-system) and [notation](../../../../NOTATION.md#estimation-model).

## Common interface

Call `f_est = est.dynamics(x_est, y_meas, t)` for the state derivative and `xhat = est.output(x_est, y_meas, t)` for feedback. Both calls use the same measurement column, including any signals the algorithm treats as known inputs. Use finite real `single` or `double` values.

| Signal | Size | Meaning |
| --- | --- | --- |
| `x_est`, `f_est` | `NumStates` by 1 | Estimator state and derivative. Both are 0-by-1 for a stateless model. |
| `y_meas` | `NumMeasurements` by 1 | Column returned by the [measurement model](../+measurement/CODE.md) or supplied directly by the caller. |
| `t` | Scalar | Nonnegative time in seconds. |
| `xhat` | `NumOutputs` by 1 | Feedback in the order, units and frames [expected by the controller](../../../../docs/theory/control.md#feedback-information). |

Only `NumStates` contributes to the [aircraft state layout](../../CODE.md#working-with-state-columns). Use `states.Estimator` for `x_est`. Keep all evolving filter variables there, including any that the controller does not need.

## Identity estimator

`aces.estimatorModel("Identity", numMeasurements)` constructs an [`IdentityEstimator`](#aces.estimation.IdentityEstimator). It passes the entire measurement column through unchanged, including any measurement errors. The output has one row per measurement.

```matlab
est = aces.estimatorModel("Identity", 3);
y_meas = [18; 2; -1];
xhat = est.output(zeros(0,1), y_meas, 0);
assert(isequal(xhat, y_meas))
```

## Function handles and custom classes

`aces.estimatorModel(numStates, numMeasurements, numOutputs, f_est, h_est)` constructs a [`FunctionEstimator`](#aces.estimation.FunctionEstimator). Specify the three dimensions as nonnegative integers. Both handles take `(x_est, y_meas, t)`. Capture fixed parameters in the handles. For a stateless selection, set `numStates` to zero and use `@(x_est, ~, ~) x_est` for the empty derivative.

Here a one-state estimator reports north velocity in m/s. The first measurement is north velocity in m/s and the second is north acceleration in m/s². The estimator uses the acceleration to propagate velocity and the velocity measurement to correct it.

```matlab
gain = 2;  % 1/s
f_est = @(x_est, y_meas, ~) y_meas(2) + gain*(y_meas(1) - x_est);
h_est = @(x_est, ~, ~) x_est;
est = aces.estimatorModel(1, 2, 1, f_est, h_est);
x_est = 17;
y_meas = [18; 0.5];
assert(est.dynamics(x_est, y_meas, 0) == 2.5)
assert(est.output(x_est, y_meas, 0) == 17)
```

For a custom value class, subclass [`aces.estimation.EstimatorModel`](#aces.estimation.EstimatorModel), call `obj@aces.estimation.EstimatorModel(numStates, numMeasurements, numOutputs)` in its constructor and implement `f_est = dynamics(obj, x_est, y_meas, t)` and `xhat = output(obj, x_est, y_meas, t)`. Pass the constructor handle and its arguments to `aces.estimatorModel`. Both maps must give the same result on repeated calls with identical inputs. Keep access to aircraft and environment signals confined to `y_meas`.

Run [`EstimatorModels`](../../../README.md#matlab-model-classes) to compare identity feedback, component selection and a first-order filter in an aircraft model.

## API reference

::: +aces.estimatorModel
    handler: matlab
    options:
      heading_level: 3
      show_root_heading: true
      show_signature: true
      show_source: false

::: +aces.estimation
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      filters: ["!^(dynamics|output|checkInputs)$"]
      merge_constructor_into_class: true
      show_signature: true
      show_source: false
