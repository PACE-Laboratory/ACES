# -----------------------------------------------------------------------------
# Estimator definitions
# -----------------------------------------------------------------------------

"""Stateless identity estimator that returns a copy of `y_meas`."""
struct IdentityEstimator <: AbstractEstimator end

state_dimension(::IdentityEstimator) = 0

"""
    FunctionEstimator(n_est, f, h)

General estimator with user-supplied callables `f(x_est, y_meas, t)` and
`h(x_est, y_meas, t)`. Treat both input vectors as read-only. Include
known inputs in the measurement vector and select them inside the callbacks.
"""
struct FunctionEstimator{F,H} <: AbstractEstimator
    n_est::Int
    drift::F
    output::H
    function FunctionEstimator(n_est::Integer, drift::F, output::H) where {F,H}
        n_est >= 0 || throw(ArgumentError("n_est must be nonnegative"))
        new{F,H}(n_est, drift, output)
    end
end

state_dimension(model::FunctionEstimator) = model.n_est

# -----------------------------------------------------------------------------
# Estimator dynamics and output interface
# -----------------------------------------------------------------------------

"""
    f_est(model, x_est, y_meas, t)

Return the estimator state derivative given its state, measurement and time.
"""
function f_est(
    ::IdentityEstimator,
    x_est::AbstractVector,
    y_meas::AbstractVector,
    t::Real,
)
    isempty(x_est) || throw(DimensionMismatch("the identity estimator has no state"))
    return empty_state(eltype(x_est))
end

function f_est(
    model::FunctionEstimator,
    x_est::AbstractVector,
    y_meas::AbstractVector,
    t::Real,
)
    length(x_est) == state_dimension(model) ||
        throw(DimensionMismatch("x_est has the wrong length"))
    return model.drift(x_est, y_meas, t)
end

"""
    h_est(model, x_est, y_meas, t)

Return the feedback vector `xhat` given the estimator state, measurement and time.
"""
function h_est(
    ::IdentityEstimator,
    x_est::AbstractVector,
    y_meas::AbstractVector,
    t::Real,
)
    isempty(x_est) || throw(DimensionMismatch("the identity estimator has no state"))
    return copy(y_meas)
end

function h_est(
    model::FunctionEstimator,
    x_est::AbstractVector,
    y_meas::AbstractVector,
    t::Real,
)
    length(x_est) == state_dimension(model) ||
        throw(DimensionMismatch("x_est has the wrong length"))
    return model.output(x_est, y_meas, t)
end
