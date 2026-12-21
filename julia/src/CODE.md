# Julia Code: Simulation Assembly

This page documents the Julia interface that combines subsystem models into a simulation. See the [simulation assembly theory](../../docs/theory/simulation.md) for the state ordering, signal dependencies, and assembled ODE/SDE equations.

Use Julia help (for example, `?ACES.simulate`) for the docstrings and method signatures of the installed version.

## Exports and Qualified Interfaces

`using ACES` imports model types, `empty_state`, the dimension queries, state-access functions, attitude conversions (`q_IB`, `R_IB`, and `Θ`), `altitude`, `fixed_wing_air_data`, and the aircraft construction, validation, signal, problem, and simulation APIs. These are the names used when configuring a simulation and inspecting its results.

Low-level interfaces are declared `public` without being exported. Call them with `ACES.` or explicitly import the names needed for standalone subsystem evaluation or custom model development. This includes `RealT`, `Vec3`, `Vec4`, `Vec6`, and `Mat3`; rigid-body mathematical operators; environment, wind, aerodynamic, actuator, measurement, estimator, and controller evaluation hooks; and `simulation_drift!` and `simulation_diffusion!`. For example, use `ACES.h_ctrl(...)` to evaluate a controller, `ACES.ℳ(body)` to inspect its generalized mass matrix, or `import ACES: F_model` before extending `F_model` unqualified. Custom models should normally use `import ACES` and qualified method definitions as shown in the subsystem documentation.

Names without an `export` or `public` declaration are implementation details, including solver imports and helpers such as `_controller_actuator_outputs`, `_resolve_wind` and `_resolve_measurement`.

## Constructing an Aircraft Model

`AircraftModel` stores one concrete implementation of every subsystem. Model selection is explicit: construct the subsystem instances and pass them to the keyword constructor.

```julia
model = AircraftModel(
    rigid_body=RigidBody(m, inertia),
    environment=Environment(),
    wind=ConstantWind(),
    aerodynamics=Aerodynamics(nominal_aerodynamics),
    actuator=nothing,
    measurement=IdealMeasurement(:rigid_body),
    estimator=estimator_model,
    controller=controller_model,
)
```

Set `actuator=nothing` when the ideal relation `δ = u` should be used without an actuator state. The [controller](models/control/CODE.md) computes the command from its state, the estimator output `xhat` and time for every actuator configuration.

The [measurement model](models/measurement/CODE.md) and [estimator](models/estimation/CODE.md) determine which signals reach the controller. Assembly calls `h_meas(model.measurement, states.x_meas, x, t)` with the full state `x`. Assembly calls `h_est(model.estimator, states.x_est, y_meas, t)` for feedback and `f_est(model.estimator, states.x_est, y_meas, t)` for the estimator derivative using the same measurement vector.

The keyword constructor binds `IdealMeasurement()` to the aircraft so that it can report `[x; ϖ; y_res]`. Assembly reuses the wind and residual outputs for the dynamics. The residual must be available before the controller runs.

The keyword constructor resolves `IdealMeasurement(:rigid_body)` from this aircraft's `state_layout` during construction, including Euler, quaternion, and custom rigid-body state dimensions. The resulting measurement returns a view of the raw rigid-body coordinates, which consumers must treat as read-only; `IdentityEstimator` returns a copy. Other measurement models and `IdealMeasurement(h)` callbacks pass through unchanged. See the [measurement documentation](models/measurement/CODE.md) for standalone evaluation and aliasing details.

`simulation_signals(model, x, t)` evaluates the environment through `environment(model.environment, rb_state.s)`, using only the current inertial position. Custom environment models must implement this two-argument interface and return `(g=..., ρ=...)`. Environment outputs have no explicit time dependence; they can change as the aircraft position changes.

Assembly calls all three [wind maps](models/wind/CODE.md#state-inputs) with `(model.wind, states.x_w, states.x_rb, t)`. The keyword constructor binds the selected rigid-body model to `FrozenWindField` and `ShapingFilterWind` for decoding and leaves custom wind models unchanged. The decoded `rb_state` remains available in the returned signals.

## State Assembly

`state_layout(model)` reports the range occupied by each subsystem in the flat integration state. Use `initial_state` to assemble initial conditions and `state_components` to recover non-copying views:

```julia
x0 = initial_state(
    model;
    x_rb=x_rb0,
    x_aero=x_aero0,
    x_act=x_act0,
)

layout = state_layout(model)
states = state_components(model, x0)
```

Keywords for zero-dimensional states may be omitted. Keywords for nonzero-dimensional optional states default to zero vectors of the required length.

## Validation and Simulation

Assembly requires vector outputs from `h_meas` and `h_est` and derivative vectors matching the corresponding state lengths from `f_meas` and `f_est`.

Call `validate(model, x0)` before a simulation when constructing or debugging a custom model. `simulation_problem` and `simulate` perform the same initial preflight automatically.

`simulation_problem` returns an `ODEProblem` when the total noise dimension is zero and an `SDEProblem` otherwise. With no explicit `solver`, `simulate` uses SciML's standard automatic ODE algorithm for deterministic problems and adaptive Euler-Maruyama for general-noise stochastic problems. An explicit solver and all other solver keywords are forwarded to SciML:

```julia
validate(model, x0)
solution = simulate(model, x0, (0.0, 10.0); abstol=1e-9, reltol=1e-9)
```

The in-place functions `ACES.simulation_drift!` and `ACES.simulation_diffusion!` are public but unexported for advanced workflows such as constructing a customized SciML problem. Most users should prefer `simulation_problem` or `simulate`.

## Saved Results

Plotting belongs to downstream aircraft projects. ACES has no plotting API or plotting dependencies. Use `state_components(model, x)` and `state_view(model.rigid_body, x_rb)` to decode saved states, `Θ(rb.R_IB)` for principal Euler angles, and `simulation_signals(model, x, t)` to recover controller commands and actuator outputs at saved times. These public data interfaces support the downstream project's choice of plotting backend; no integration or interpolation is needed to inspect saved histories.

## Shared Model Interface

Every stateful subsystem implements `state_dimension`. Stochastic wind, aerodynamic-residual, and measurement models also implement `noise_dimension`. A stateless implementation should return zero and may use `empty_state` for its drift.

| Interface | Purpose |
| --- | --- |
| `ACES.RealT` | Default floating-point scalar used by ACES constructors. |
| `ACES.Vec3` | Statically sized three-vector. |
| `ACES.Vec4` | Statically sized four-vector. |
| `ACES.Vec6` | Statically sized six-vector. |
| `ACES.Mat3` | Statically sized 3 × 3 matrix. |
| `ACES.empty_state` | Return an empty statically sized state vector with scalar type `T`. |
| `ACES.state_dimension` | Return the number of states of `model`. |
| `ACES.noise_dimension` | Return the number of independent Wiener process inputs carried by `model`. |

## Composition and State API

| Interface | Purpose |
| --- | --- |
| `ACES.AircraftModel` | Concrete selection of every subsystem used by one simulation. |
| `ACES.StateLayout` | Ranges identifying each subsystem inside the flat simulation state `x`. |
| `ACES.state_layout` | Return the canonical flat-state layout implied by an `AircraftModel`. |
| `ACES.state_components` | Return non-copying, named views of every subsystem state in `x`. |
| `ACES.initial_state` | Assemble subsystem initial conditions in the canonical flat-state order. |
| `ACES.simulation_signals` | Evaluate derived environment, wind, actuator, measurement, estimation, control, and aerodynamic signals at one simulation state and time. |
| `ACES.validate` | Preflight an assembled aircraft model at initial state `x0` and time `t`. |

## Numerical Problem API

| Interface | Purpose |
| --- | --- |
| `ACES.simulation_drift!` | In-place drift function used by `ODEProblem` and `SDEProblem`. |
| `ACES.simulation_diffusion!` | In-place block diffusion function used by `SDEProblem`. |
| `ACES.simulation_problem` | Construct an `ODEProblem` when all selected models are deterministic, or a general-noise `SDEProblem` when any wind, residual, or measurement model has nonzero diffusion dimension. |
| `ACES.simulate` | Build and solve the appropriate SciML problem. |
