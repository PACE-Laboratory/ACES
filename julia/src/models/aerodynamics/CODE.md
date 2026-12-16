# Julia Code: Aerodynamics

This page documents nominal aerodynamic models, stochastic load residuals, and derived fixed-wing air data. See the [aerodynamics theory](../../../../docs/theory/aerodynamics.md) for the force, moment, and residual equations.

The model types and `fixed_wing_air_data` are exported. The evaluation and extension interfaces `F_model`, `M_model`, `h_model`, `f_aero`, `f_res`, `σ_res`, `h_res`, and `aerodynamic_loads` are public but unexported. Use `ACES.` qualification or import individual names explicitly.

## Composing Nominal and Residual Models

`Aerodynamics` combines one nominal model with an optional stochastic residual:

```julia
nominal = QuasiSteadyAerodynamics(force_function, moment_function)
aerodynamics = Aerodynamics(nominal)

residual = LinearAerodynamicResidual(A_res, L_res, G_res)
stochastic_aerodynamics = Aerodynamics(nominal, residual)
```

Both outputs use body-frame components in force-then-moment order. The two models receive the same flow, unsteady state, actuator configuration, and density.

```julia
y_model = ACES.h_model(nominal, v_r, ω_r, x_aero, δ, ρ)
y_res = ACES.h_res(residual, x_res, v_r, ω_r, x_aero, δ, ρ)
loads = ACES.aerodynamic_loads(stochastic_aerodynamics, x_aero, x_res, v_r, ω_r, δ, ρ)
```

`aerodynamic_loads` adds the two six-vectors and returns the first three entries as `loads.F` and the last three as `loads.M`. With `NoAerodynamicResidual()`, the correction is a zero six-vector.

## Defining a Custom Nominal Model

Aircraft-specific aerodynamic models should normally be defined outside ACES:

```julia
struct MyAerodynamics <: ACES.AbstractAerodynamicModel
    # geometry, coefficient tables, and other aircraft data
end

ACES.state_dimension(model::MyAerodynamics) = n_aero
ACES.F_model(model::MyAerodynamics, v_r, ω_r, x_aero, δ, ρ) = ...
ACES.M_model(model::MyAerodynamics, v_r, ω_r, x_aero, δ, ρ) = ...
ACES.f_aero(model::MyAerodynamics, x_aero, v_r, ω_r, δ, ρ) = ...
```

The default `h_model` stacks the body-frame three-vectors returned by `F_model` and `M_model`. A model that computes both loads in one operation can implement `ACES.h_model(model::MyAerodynamics, v_r, ω_r, x_aero, δ, ρ)` directly. `f_aero` returns an `n_aero`-vector. For a stateless model, return zero from `state_dimension` and use `empty_state(eltype(x_aero))` for the drift.

## Defining a Custom Residual Model

A stochastic residual subtypes `AbstractAerodynamicResidualModel` and implements `state_dimension`, `noise_dimension`, `f_res`, `σ_res`, and `h_res`. Each evaluation method takes `(model, x_res, v_r, ω_r, x_aero, δ, ρ)`. The drift returns an `n_res`-vector, the diffusion returns an `n_res × m_res` matrix, and `h_res` returns the six-vector `[ΔF; ΔM]`. The correction may be nonlinear and may remain nonzero at zero residual state.

To migrate a custom residual from the former `g_res` interface, implement `h_res` and perform any matrix multiplication inside that method. The built-in `LinearAerodynamicResidual` accepts the same `6 × n_res` matrix `G_res` and returns `G_res * x_res`.

## Model Types

| Interface | Purpose |
| --- | --- |
| `ACES.AbstractAerodynamicModel` | Abstract interface for nominal aerodynamic models. |
| `ACES.AbstractAerodynamicResidualModel` | Abstract interface for stochastic aerodynamic-residual models. |
| `ACES.Aerodynamics` | Nominal and residual aerodynamic models evaluated as one subsystem. |
| `ACES.QuasiSteadyAerodynamics` | Stateless nominal aerodynamic force and moment functions. |
| `ACES.NoAerodynamicResidual` | Aerodynamic residual with no state or noise and six zero load components. |
| `ACES.LinearAerodynamicResidual` | Linear stochastic aerodynamic residual with drift `A_res*x_res`, diffusion `L_res`, and load output `G_res*x_res`. |

## Nominal and Residual Interfaces

| Interface | Purpose |
| --- | --- |
| `ACES.F_model` | Evaluate nominal body-frame aerodynamic force. |
| `ACES.M_model` | Evaluate nominal body-frame aerodynamic moment. |
| `ACES.h_model` | Return the nominal body-frame six-vector `[F_model; M_model]`. |
| `ACES.f_aero` | Evaluate unsteady-aerodynamics state drift. |
| `ACES.f_res` | Evaluate aerodynamic-residual state drift. |
| `ACES.σ_res` | Evaluate aerodynamic-residual diffusion. |
| `ACES.h_res` | Return the body-frame load correction `[ΔF; ΔM]` as a six-vector. |
| `ACES.aerodynamic_loads` | Add the six-vectors from `h_model` and `h_res` and return the simulated body-frame loads as a named tuple `(F, M)` of three-vectors. |

## Derived Air Data

| Interface | Purpose |
| --- | --- |
| `ACES.fixed_wing_air_data` | Return airspeed `V`, angle of attack `α`, and sideslip angle `β`. |
