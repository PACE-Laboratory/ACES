using ACES
using ACES: f_meas, σ_meas, h_meas
using LinearAlgebra
using Test

@testset "Measurement" begin
    ideal = IdealMeasurement((x, t) -> x[1:2])
    @test h_meas(ideal, empty_state(), [1.0, 2.0], 0.0) == [1.0, 2.0]
    @test isempty(f_meas(ideal, empty_state(), zeros(2), 0.0))
    @test size(σ_meas(ideal, empty_state(), zeros(2), 0.0)) == (0, 0)
    @test_throws ArgumentError IdealMeasurement(:unknown)
    selector = IdealMeasurement(:rigid_body)
    @test state_dimension(selector) == 0
    @test noise_dimension(selector) == 0
    @test_throws ArgumentError h_meas(selector, empty_state(), zeros(13), 0.0)

    colored = OrnsteinUhlenbeckMeasurement(
        0.5,
        Matrix{Float64}(I, 2, 2),
        (x, t) -> x,
    )
    @test f_meas(colored, [1.0, -1.0], zeros(2), 0.0) == [-2.0, 2.0]
    @test σ_meas(colored, zeros(2), zeros(2), 0.0) ≈ 2I
    @test h_meas(colored, [0.1, -0.1], [1.0, 2.0], 0.0) == [1.1, 1.9]
end
