# Julia Code: Environment

This page documents gravity, atmospheric-density, and composite environment models. See the [environment theory](../../../../docs/theory/environment.md) for the NED altitude convention and atmosphere equations.

The model types and `altitude` are exported. The evaluation and extension interfaces `gravity`, `density`, and `environment` are public but unexported; call them as `ACES.gravity`, `ACES.density`, and `ACES.environment`, or import individual names explicitly.

## Built-In Models

The default `Environment()` combines uniform positive-down gravity with constant atmospheric density of `1.225 kg/m³`. Select `NASAMetricAtmosphere()` explicitly to use the NASA metric atmosphere:

```julia
default_environment = Environment()
nasa_environment = Environment(UniformGravity(), NASAMetricAtmosphere())

custom_environment = Environment(
    UniformGravity(9.80665),
    ExponentialDensity(1.225, 0.0, 8_500.0);
    h0=250.0,
)
```

The `h0` keyword is the mean-sea-level altitude of the NED-frame origin. Calling `environment(model, s)` returns a named tuple `(g=..., ρ=...)`. The interface takes only the model and inertial position, with no time argument or explicit time dependence.

## Defining Custom Environment Models

A complete application-specific environment can implement the top-level interface directly:

```julia
struct TabulatedEnvironment <: ACES.AbstractEnvironmentModel
    # tables and interpolation data
end

ACES.environment(model::TabulatedEnvironment, s) = (
    g=...,
    ρ=...,
)
```

The returned `g` must be a three-vector expressed in the inertial frame, and `ρ` must be a nonnegative scalar.

Reusable gravity or density components can instead subtype `AbstractGravityModel` or `AbstractDensityModel` and implement `gravity(model, s)` or `density(model, h)`. They can then be composed with `Environment`, which evaluates gravity at inertial position `s` and density at MSL altitude `altitude(s, model.h0)`. The composite accessors `gravity(model::Environment, s)` and `density(model::Environment, s)` also take only the model and position.

## Model Types

| Interface | Purpose |
| --- | --- |
| `ACES.AbstractEnvironmentModel` | Abstract interface for complete environment models. |
| `ACES.AbstractGravityModel` | Abstract interface for gravity models. |
| `ACES.AbstractDensityModel` | Abstract interface for atmospheric-density models. |
| `ACES.Environment` | Compose gravity and density models for an NED frame whose origin is at MSL altitude `h0`. |
| `ACES.UniformGravity` | Uniform positive-down gravitational acceleration in the NED frame. |
| `ACES.ConstantDensity` | Constant air density. |
| `ACES.ExponentialDensity` | Exponential atmospheric density model referenced to altitude `h0`. |
| `ACES.NASAMetricAtmosphere` | NASA Glenn metric standard atmosphere model. |

## Evaluation API

| Interface | Purpose |
| --- | --- |
| `ACES.altitude` | Return altitude above mean sea level from an NED position. |
| `ACES.gravity` | Evaluate gravity at an inertial position. |
| `ACES.density` | Evaluate density at an altitude or, for a complete environment, an inertial position. |
| `ACES.environment` | Return `(g=..., ρ=...)` at inertial position `s`, without explicit time dependence. |
