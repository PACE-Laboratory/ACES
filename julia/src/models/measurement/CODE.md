# Julia Code: Measurement

The [measurement model](../../../../docs/theory/measurement.md) produces the vector `y_meas` supplied to the [estimator](../estimation/CODE.md). It defines the order, units and frames of all entries, including any known inputs.

## Built-In Measurement Models

`IdealMeasurement()` implements the [ideal measurement model](../../../../docs/theory/measurement.md#ideal-measurement-model). Pass it to the keyword `AircraftModel` constructor to report `[x; ϖ; y_res]` with length `n_x + 12`. The six wind entries and six residual entries are present even for stateless models. For standalone evaluation use `ACES.h_meas(aircraft.measurement, empty_state(), x, t)` after construction.

With a non-feedthrough actuator, ACES computes `δ` from the actuator state and relative velocities before evaluating the residual. With direct feedthrough or `actuator=nothing`, `h_res` must work without inspecting `δ`. Reading the unavailable configuration raises `ArgumentError` because single-pass assembly cannot resolve a potential algebraic loop. Both built-in residual models work with direct feedthrough.

Use `IdealMeasurement(h)` to select a custom vector instead.

```julia
measurement = IdealMeasurement((x, t) -> measured_quantities(x, t))
```

For ideal measurement of just the rigid-body state, use `measurement=IdealMeasurement(:rigid_body)` in the keyword `AircraftModel` constructor. The constructor resolves the selector using its own `state_layout`, so the rigid-body model can be constructed inline and no callback, dimension lookup, or explicit copy is needed. The output retains the raw integration coordinates (including the selected attitude representation), excludes all other subsystem states, and is a view into the supplied simulation state; consumers must treat it as read-only. `IdentityEstimator` continues to return an independent copy. Other symbol selectors throw `ArgumentError` immediately.

The selector is a configuration request until aircraft construction. For standalone evaluation, call `h_meas(aircraft.measurement, x_meas, x, t)` on the resolved measurement; calling `h_meas` on an unresolved selector throws `ArgumentError`. A resolved measurement is bound to that aircraft's layout; use a fresh `IdealMeasurement(:rigid_body)` request when constructing an aircraft with a different layout. A state shorter than the resolved rigid-body range throws `DimensionMismatch`. The existing callable form retains its callable's output and aliasing behavior unchanged.

`OrnsteinUhlenbeckMeasurement` adds a colored disturbance state to a nominal measurement.

```julia
measurement = OrnsteinUhlenbeckMeasurement(
    0.25,
    sqrt_R,
    (x, t) -> measured_quantities(x, t),
)
```

The nominal callable must return the same number of outputs as the row count of `sqrt_R`.

## Defining Custom Measurements

Subtype `AbstractMeasurementModel` and implement `state_dimension`, `noise_dimension` and the three qualified maps below. Each takes `(model, x_meas, x, t)`. Treat both state vectors as read-only. The [assembly](../../CODE.md) supplies the measurement state as a view into the full simulation state and places its diffusion block after the wind and residual blocks.

## Measurement Models and Interface

| Interface | Purpose |
| --- | --- |
| `ACES.AbstractMeasurementModel` | Abstract interface for measurement models. |
| `ACES.IdealMeasurement` | Full ideal measurement, rigid-body selection or custom deterministic map. |
| `ACES.OrnsteinUhlenbeckMeasurement` | Ornstein-Uhlenbeck colored measurement disturbance added to `h(x, t)`. |
| `ACES.f_meas` | Return a vector of length `n_meas`. |
| `ACES.σ_meas` | Return an `n_meas × m_meas` matrix. |
| `ACES.h_meas` | Return the measurement vector `y_meas` of length `p_meas`. |
