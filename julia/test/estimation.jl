using ACES
using ACES: f_est, h_est
using Test

@testset "Estimation" begin
    estimator = IdentityEstimator()
    y_meas = Float32[4, 5]
    xhat = h_est(estimator, empty_state(Float32), y_meas, 0.0)
    @test xhat == y_meas
    @test !Base.mightalias(xhat, y_meas)
    @test f_est(estimator, empty_state(Float32), y_meas, 0.0) === empty_state(Float32)

    functional = FunctionEstimator(
        1,
        (x_est, y_meas, t) -> y_meas .- x_est .* t,
        (x_est, y_meas, t) -> x_est .+ y_meas .* t,
    )
    @test f_est(functional, [1.0], [3.0], 2.0) == [1.0]
    @test h_est(functional, [1.0], [3.0], 2.0) == [7.0]
    for model in (estimator, functional), hook in (f_est, h_est)
        x_est = zeros(state_dimension(model))
        @test !applicable(hook, model, x_est, y_meas, zeros(13), 0.0)
        @test_throws DimensionMismatch hook(model, [1.0, 2.0], y_meas, 0.0)
    end
end
