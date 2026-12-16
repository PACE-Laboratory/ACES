# Julia Code: Wind

This page documents deterministic wind fields, stochastic shaping filters, and the wind triangle. See the [wind theory](../../../../docs/theory/wind.md) for frame conventions and the generalized wind definition.

The model types are exported. The evaluation and extension interfaces `f_w`, `σ_w`, and `h_w`, and the utilities `wind_triangle`, `body_wind_gradient`, `wind_angular_velocity`, and `fixed_wing_angular_velocity`, are public but unexported. Use `ACES.` qualification or import individual names explicitly, including callbacks such as `ACES.wind_angular_velocity` passed to `FrozenWindField`.

## Built-In Models

Use `ConstantWind` for spatially uniform translational and angular wind:

```julia
wind = ConstantWind([5.0, 0.0, 0.0], zeros(3))
```

Use `FrozenWindField` when inertial-frame wind and its spatial gradient are available as functions:

```julia
wind = FrozenWindField(
    (s, t) -> wind_velocity(s, t),
    (s, t) -> wind_gradient(s, t),
)
```

`ShapingFilterWind` represents continuous-time stochastic turbulence. Its matrix dimensions define both the wind-state dimension and Wiener-process dimension.

## Defining a Custom Wind Model

A user-defined model subtypes `AbstractWindModel` and implements:

```julia
ACES.state_dimension(model::MyWind) = n_w
ACES.noise_dimension(model::MyWind) = m_w
ACES.f_w(model::MyWind, x_w, x_rb, t) = ...
ACES.σ_w(model::MyWind, x_w, x_rb, t) = ...
ACES.h_w(model::MyWind, x_w, x_rb, t) = ...
```

`f_w` returns an `n_w`-vector, `σ_w` returns an `n_w × m_w` matrix, and `h_w` returns the six-vector `[w; ω_w]`. The decoded rigid-body argument exposes `s`, `R_IB`, `v`, and `ω`. A deterministic model may omit `noise_dimension` because its default is zero, but it must still provide a correctly sized zero-column diffusion when the method is called.

## Model Types

| Interface | Purpose |
| --- | --- |
| `ACES.AbstractWindModel` | Abstract interface for wind models. |
| `ACES.ConstantWind` | Spatially uniform and stationary generalized wind velocity. |
| `ACES.FrozenWindField` | Analytic or numerical frozen wind field and its inertial-frame spatial gradient. |
| `ACES.ShapingFilterWind` | Continuous-time stochastic wind shaping filter. |

## Wind Interface

| Interface | Purpose |
| --- | --- |
| `ACES.f_w` | Evaluate wind-model drift `f_w`. |
| `ACES.σ_w` | Evaluate wind-model diffusion `σ_w`. |
| `ACES.h_w` | Evaluate generalized wind output `h_w = [w; ω_w]`. |
| `ACES.wind_triangle` | Return body-frame air-relative translational and angular velocities. |

## Gradient Utilities

| Interface | Purpose |
| --- | --- |
| `ACES.body_wind_gradient` | Transform an inertial-frame wind gradient into the body frame. |
| `ACES.wind_angular_velocity` | Return angular wind from the skew-symmetric part of a body-frame gradient. |
| `ACES.fixed_wing_angular_velocity` | Return the fixed-wing apparent angular-wind approximation. |
