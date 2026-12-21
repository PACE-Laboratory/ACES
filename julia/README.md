# ACES — Julia

This is the Julia implementation of [ACES (Aircraft Control and Estimation Simulator)](../README.md), a modular package for aircraft flight dynamics, control, and estimation. It assembles interchangeable rigid-body, environment, wind, aerodynamic, actuator, measurement, estimator, and controller models into an ODE or SDE simulation.

ACES is currently under active development. The public interfaces are usable for experiments and aircraft-specific model development, but may change before the first stable release.

## Installation

Until ACES is registered, install the development version directly from GitHub:

```julia
using Pkg
Pkg.add(url="https://github.com/PACE-Laboratory/ACES.git", subdir="julia")
```

To work from a local checkout instead:

```sh
git clone https://github.com/PACE-Laboratory/ACES.git
cd ACES/julia
julia --project=. -e 'using Pkg; Pkg.instantiate()'
```

## Quick start

The following example constructs a deterministic, zero-aerodynamic-load aircraft and simulates its motion under gravity:

```julia
using ACES
using LinearAlgebra

zero_aerodynamics = QuasiSteadyAerodynamics(
    (v_r, ω_r, x_aero, δ, ρ) -> zeros(eltype(v_r), 3),
    (v_r, ω_r, x_aero, δ, ρ) -> zeros(eltype(v_r), 3),
)

estimator = IdentityEstimator()

# The rigid-body measurement and identity estimator supply the rigid-body state as xhat.
controller = FunctionController(
    0,
    (x_ctrl, xhat, t) -> empty_state(eltype(x_ctrl)),
    (x_ctrl, xhat, t) -> [0.0],
)

aircraft = AircraftModel(
    rigid_body=RigidBody(1.0, Matrix{Float64}(I, 3, 3)),
    environment=Environment(),
    wind=ConstantWind(),
    aerodynamics=Aerodynamics(zero_aerodynamics),
    actuator=nothing,
    measurement=IdealMeasurement(:rigid_body),
    estimator=estimator,
    controller=controller,
)

# Unit-quaternion rigid-body state:
# [position; quaternion; body velocity; body angular velocity]
x_rb0 = [
    0.0, 0.0, 0.0,
    1.0, 0.0, 0.0, 0.0,
    20.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
]
x0 = initial_state(aircraft; x_rb=x_rb0)

# Preflight the selected interfaces and initial dimensions. This validation is
# also performed automatically by simulation_problem and simulate.
validate(aircraft, x0)

solution = simulate(
    aircraft,
    x0,
    (0.0, 5.0);
    abstol=1e-9,
    reltol=1e-9,
)

final_states = state_components(aircraft, solution.u[end])
final_rigid_body = state_view(aircraft.rigid_body, final_states.x_rb)
```

For [full ideal feedback](src/models/measurement/CODE.md#built-in-measurement-models), pair `measurement=IdealMeasurement()` with `IdentityEstimator()`. The controller receives `[x; ϖ; y_res]` when the residual can be computed before the command.

`IdealMeasurement(:rigid_body)` automatically selects the raw rigid-body state coordinates using the aircraft's state layout, so no separate rigid-body binding, manual slice, dimension lookup, or explicit copy is needed. Its output is a view into the simulation state that consumers must treat as read-only; `IdentityEstimator` returns an independent copy.

`state_layout(aircraft)` reports the range assigned to every subsystem, while `state_components(aircraft, x)` returns non-copying named views of those blocks.

To evaluate [wind](src/models/wind/CODE.md#state-inputs) at the final sample, use `ACES.h_w(aircraft.wind, final_states.x_w, final_states.x_rb, solution.t[end])`. All three wind hooks take the full rigid-body vector. Use `final_rigid_body` for inspecting decoded quantities.

## Visualizing saved results

Plotting is owned by downstream aircraft projects, such as NonlinearQuadrotor. ACES has no plotting dependencies or plotting API. Decode saved samples with `state_components` and `state_view`, convert rotations with `Θ`, and recover controller commands and actuator outputs with `simulation_signals`. Use the plotting library and publication settings selected by the downstream project.

## Aircraft-specific models

Reusable baseline models live under `src/models/`. A model specific to an aircraft should normally live in the user's workspace or in a separate Julia package. Define a concrete subtype and extend the ACES interface functions:

```julia
module MyAircraftModels

import ACES

struct MyAerodynamics <: ACES.AbstractAerodynamicModel
    reference_area::Float64
end

ACES.state_dimension(::MyAerodynamics) = 0

ACES.F_model(model::MyAerodynamics, v_r, ω_r, x_aero, δ, ρ) = begin
    speed_squared = sum(abs2, v_r)
    drag = 0.5 * ρ * model.reference_area * 0.02 * speed_squared
    [-drag, zero(drag), zero(drag)]
end

ACES.M_model(model::MyAerodynamics, v_r, ω_r, x_aero, δ, ρ) = begin
    zeros(eltype(v_r), 3)
end

ACES.f_aero(::MyAerodynamics, x_aero, v_r, ω_r, δ, ρ) =
    ACES.empty_state(eltype(x_aero))

end
```

Load that file and select the model explicitly:

```julia
include("MyAircraftModels.jl")
using .MyAircraftModels

aerodynamics = Aerodynamics(MyAircraftModels.MyAerodynamics(16.2))
```

The same pattern applies to custom wind, actuator, measurement, estimator, controller, environment, and rigid-body models. Model evaluation hooks such as `F_model`, `f_aero`, and `h_ctrl` are public but unexported: use `ACES.` qualification or explicitly import the names you need. Model types, simulation entry points, state-access functions, and attitude conversions remain available through `using ACES`. The `validate` preflight is intended to catch missing methods, incorrect state dimensions, invalid diffusion blocks, and violations of the actuator feedthrough declaration before integration starts.

## Documentation

The shared [notation reference](../NOTATION.md) and [simulation theory](../docs/theory/simulation.md) define the canonical mathematics and simulation contracts for both implementations. See [model design](../docs/design/architecture.md) for subsystem composition. Julia-specific implementation and API documentation lives in the `CODE.md` files beside the corresponding source files and in public docstrings.

Start with [simulation assembly](src/CODE.md) or go directly to [rigid-body dynamics](src/models/rigid_body/CODE.md), [environment](src/models/environment/CODE.md), [wind](src/models/wind/CODE.md), [aerodynamics](src/models/aerodynamics/CODE.md), [actuators](src/models/actuators/CODE.md), [measurement](src/models/measurement/CODE.md), [estimation](src/models/estimation/CODE.md), or [control](src/models/control/CODE.md).

See the [ACES documentation site](https://pace-laboratory.github.io/ACES/) or the [local build instructions](../README.md#documentation).

## Testing

From the `julia/` directory, run the package test suite with:

```sh
julia --project=. -e 'using Pkg; Pkg.test()'
```

## License

ACES is distributed under the BSD 3-Clause license. See [LICENSE](../LICENSE) for the full terms.
