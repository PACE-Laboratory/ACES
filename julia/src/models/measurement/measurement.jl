# -----------------------------------------------------------------------------
# Measurement-model definitions
# -----------------------------------------------------------------------------

"""
    IdealMeasurement()
    IdealMeasurement(h)
    IdealMeasurement(:rigid_body)

Stateless, deterministic measurement. With no arguments, the keyword
`AircraftModel` constructor binds the model to report `[x; ϖ; y_res]`.
The residual must be available before the current control command.

The callable `h` owns any application-specific mapping from the complete
simulation state to quantities such as actuator configuration.

The selector `:rigid_body` is resolved by the keyword `AircraftModel`
constructor using that aircraft's state layout. It reports the raw rigid-body
coordinates as a view into `x`, which callers must treat as read-only.
Use the resolved `aircraft.measurement` for direct `h_meas` calls;
an unresolved selector cannot be evaluated. Other symbols are rejected.
"""
struct IdealMeasurement{H} <: AbstractMeasurementModel
    h::H
end

# Mark an unresolved request without capturing a partially constructed aircraft.
struct _RigidBodyMeasurementSelector end
struct _FullMeasurementSelector end

IdealMeasurement() = IdealMeasurement(_FullMeasurementSelector())

(::_FullMeasurementSelector)(x, t) = throw(ArgumentError(
    "IdealMeasurement() requires the keyword AircraftModel constructor before evaluation",
))

function _ideal_output(x, ϖ, y_res)
    ϖ isa AbstractVector && length(ϖ) == 6 ||
        throw(DimensionMismatch("h_w must return a six-vector"))
    y_res isa AbstractVector && length(y_res) == 6 ||
        throw(DimensionMismatch("h_res must return a six-vector"))
    return [x; ϖ; y_res]
end

function IdealMeasurement(selector::Symbol)
    selector === :rigid_body ||
        throw(ArgumentError("unsupported ideal measurement selector: $selector; expected :rigid_body"))
    return IdealMeasurement(_RigidBodyMeasurementSelector())
end

(::_RigidBodyMeasurementSelector)(x, t) = throw(ArgumentError(
    "IdealMeasurement(:rigid_body) must be resolved by the keyword AircraftModel constructor before evaluation",
))

struct _MeasurementStateRange
    indices::UnitRange{Int}
end

function (selection::_MeasurementStateRange)(x::AbstractVector, t)
    length(x) >= last(selection.indices) ||
        throw(DimensionMismatch("x is too short for the rigid-body measurement"))
    return @view x[selection.indices]
end

state_dimension(::IdealMeasurement) = 0
noise_dimension(::IdealMeasurement) = 0

"""
Ornstein-Uhlenbeck colored measurement disturbance added to `h(x, t)`.

The state drift is `-x_meas/τ`, diffusion is `sqrt_R/τ`, and `h` is called as
`h(x, t)`.
"""
struct OrnsteinUhlenbeckMeasurement{T<:Real,H} <: AbstractMeasurementModel
    τ::T
    sqrt_R::Matrix{T}
    h::H
end

function OrnsteinUhlenbeckMeasurement(
    τ::Real,
    sqrt_R::AbstractMatrix{<:Real},
    h,
)
    τ > 0 || throw(ArgumentError("τ must be positive"))
    size(sqrt_R, 1) > 0 ||
        throw(ArgumentError("sqrt_R must have at least one output row"))
    T = promote_type(typeof(float(τ)), float(eltype(sqrt_R)))
    return OrnsteinUhlenbeckMeasurement{T,typeof(h)}(
        T(τ),
        Matrix{T}(sqrt_R),
        h,
    )
end

state_dimension(model::OrnsteinUhlenbeckMeasurement) = size(model.sqrt_R, 1)
noise_dimension(model::OrnsteinUhlenbeckMeasurement) = size(model.sqrt_R, 2)

# -----------------------------------------------------------------------------
# Measurement SDE interface
# -----------------------------------------------------------------------------

"""Evaluate measurement-model drift `f_meas`."""
function f_meas(
    ::IdealMeasurement,
    x_meas::AbstractVector,
    x::AbstractVector,
    t::Real,
)
    isempty(x_meas) || throw(DimensionMismatch("ideal measurements have no state"))
    return empty_state(eltype(x_meas))
end

function f_meas(
    model::OrnsteinUhlenbeckMeasurement,
    x_meas::AbstractVector,
    x::AbstractVector,
    t::Real,
)
    length(x_meas) == state_dimension(model) ||
        throw(DimensionMismatch("x_meas has the wrong length"))
    return -x_meas / model.τ
end

"""Evaluate measurement-model diffusion `σ_meas`."""
σ_meas(
    ::IdealMeasurement,
    x_meas::AbstractVector{T},
    x::AbstractVector,
    t::Real,
) where {T} = zeros(T, 0, 0)

σ_meas(
    model::OrnsteinUhlenbeckMeasurement,
    x_meas::AbstractVector,
    x::AbstractVector,
    t::Real,
) = model.sqrt_R / model.τ

"""Evaluate measurement-model output `h_meas`."""
function h_meas(
    model::IdealMeasurement,
    x_meas::AbstractVector,
    x::AbstractVector,
    t::Real,
)
    isempty(x_meas) || throw(DimensionMismatch("ideal measurements have no state"))
    return model.h(x, t)
end

function h_meas(
    model::OrnsteinUhlenbeckMeasurement,
    x_meas::AbstractVector,
    x::AbstractVector,
    t::Real,
)
    length(x_meas) == state_dimension(model) ||
        throw(DimensionMismatch("x_meas has the wrong length"))
    nominal = model.h(x, t)
    length(nominal) == length(x_meas) ||
        throw(DimensionMismatch("h must return $(length(x_meas)) outputs"))
    return nominal + x_meas
end
