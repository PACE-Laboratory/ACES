# Julia Code: Wind

This page documents deterministic wind fields, stochastic shaping filters, and the wind triangle. See the [wind theory](../../../../docs/theory/wind.md) for frame conventions and the generalized wind definition.

The model types are exported. The evaluation and extension interfaces `f_w`, `σ_w`, and `h_w`, and the utilities `wind_triangle`, `body_wind_gradient`, `wind_angular_velocity`, and `fixed_wing_angular_velocity`, are public but unexported. Use `ACES.` qualification or import individual names explicitly, including callbacks such as `ACES.wind_angular_velocity` passed to `FrozenWindField`.

## State inputs

The [wind maps](../../../../docs/theory/wind.md#wind-model) all take `(model, x_w, x_rb, t)`. Supply the complete [rigid-body state vector](../rigid_body/CODE.md#selecting-an-attitude-representation) `x_rb`, including the integrated attitude coordinates. During simulation, `x_w` and `x_rb` are read-only views from [`state_components`](../../CODE.md#state-assembly). Pass `states.x_rb` directly wherever older code passed the result of `state_view`.

For example, the aircraft below points east and flies at 10 m/s with a 2 m/s tailwind. The uniform wind has no state.

```julia
using ACES

wind = ConstantWind([0.0, 2.0, 0.0])
x_w = empty_state()
x_rb = [0.0, 0, 0, 0, 0, π/2, 10, 0, 0, 0, 0, 0]
t = 0.0
ϖ = ACES.h_w(wind, x_w, x_rb, t)
relative = ACES.wind_triangle(x_rb, ϖ)
@assert relative.v_r ≈ [8.0, 0, 0]
@assert isempty(ACES.f_w(wind, x_w, x_rb, t))
@assert size(ACES.σ_w(wind, x_w, x_rb, t)) == (0, 0)
```

## Built-In Models

`ConstantWind(w, ω_w)` supplies spatially uniform wind. The translational velocity `w` is in inertial axes and the optional apparent angular velocity `ω_w` is in body axes.

`FrozenWindField` decodes position and attitude inside `h_w`. Its field callbacks still receive inertial position `s` and time `t`. For example, a vertical wind that increases eastward produces an apparent pitch rate for the aircraft above.

```julia
field = FrozenWindField(
    (s, t) -> [0.0, 0.0, 0.1*s[2]],
    (s, t) -> [0.0 0 0; 0 0 0; 0 0.1 0],
)
@assert ACES.h_w(field, x_w, x_rb, t) ≈ [0, 0, 0, 0, -0.1, 0]
```

`ShapingFilterWind` rotates the body-frame turbulent velocity into inertial axes before adding `w_bar`. Its matrix dimensions define both the wind-state dimension and Wiener-process dimension.

The `AircraftModel` keyword constructor supplies its rigid-body model to the field and filter so that both use the aircraft's `state_view` method. For standalone calls, pass `rigid_body=body` to `FrozenWindField`, `ShapingFilterWind` and `ACES.wind_triangle` to specify the layout. Without that keyword, the standalone decoder accepts the standard Julia layouts `[s; Θ; v; ω]` (12 entries) and `[s; q_IB; v; ω]` (13 entries, scalar first). Always specify the model for a custom layout, even if the length matches a standard one.

## Defining a Custom Wind Model

Custom wind models receive the original coordinates, including the sign of an integrated quaternion. If a model needs decoded quantities, store the rigid-body model as a fixed parameter and call `state_view` inside the map. This example models a vertical gust that tracks a position-dependent target with a four-second time constant.

```julia
struct VerticalGust{RB} <: ACES.AbstractWindModel
    rigid_body::RB
end

ACES.state_dimension(::VerticalGust) = 1
function ACES.f_w(model::VerticalGust, x_w, x_rb::AbstractVector, t)
    s = ACES.state_view(model.rigid_body, x_rb).s
    return [(0.1*s[3] - x_w[1]) / 4]
end
ACES.σ_w(::VerticalGust, x_w, x_rb::AbstractVector, t) = zeros(eltype(x_w), 1, 0)
ACES.h_w(::VerticalGust, x_w, x_rb::AbstractVector, t) =
    [0, 0, x_w[1], 0, 0, 0]
```

`f_w` returns an `n_w`-vector, `σ_w` returns an `n_w × m_w` matrix, and `h_w` returns the six-vector `[w; ω_w]`. For stochastic wind, define `ACES.noise_dimension(model)` to return `m_w`. The default is zero, so the deterministic gust returns a one-row, zero-column diffusion matrix.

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
