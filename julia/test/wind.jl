using ACES
using ACES: cpem, body_wind_gradient, wind_angular_velocity, wind_triangle, f_w, σ_w, h_w
using LinearAlgebra
using StaticArrays
using Test

@testset "Wind" begin
    Φ = cpem((@SVector [1.0, 2.0, 3.0]))
    @test wind_angular_velocity(Φ) ≈ [1.0, 2.0, 3.0]
    @test body_wind_gradient(Φ, Matrix{Float64}(I, 3, 3)) ≈ Φ

    constant = ConstantWind([0.0, 2.0, 0.0], [0.0, 0.0, 0.1])
    # Vertical wind increases eastward. For an eastbound aircraft this
    # produces a pitch component of -2 rad/s in the fixed-wing model.
    frozen = FrozenWindField(
        (s, t) -> (@SVector [t, 0.0, 2s[2]]),
        (s, t) -> (@SMatrix [0.0 0 0; 0 0 0; 0 2 0]),
    )
    B_w = [1.0 0 0 0 0 0; 0 1.0 0 0 0 0]
    shaping = ShapingFilterWind(
        [-1.0 0.0; 0.0 -2.0],
        B_w,
        [1.0 0.0; 0.0 1.0; 0.0 0.0],
        [0.0 0.0; 0.0 0.0; 1.0 1.0],
        [1.0, 0.0, 0.0],
    )

    for coordinates in ([0.0, 0.0, π/2], [1.0, 0, 0, 1.0] / sqrt(2))
        x_rb = [1.0; 2.0; 3.0; coordinates; 10.0; 0.0; 0.0; 0.1; 0.2; 0.3]
        ϖ = h_w(constant, empty_state(), x_rb, 0.0)
        relative = wind_triangle(x_rb, ϖ)
        @test relative.v_r ≈ [8.0, 0.0, 0.0] atol=1e-14
        @test relative.ω_r ≈ [0.1, 0.2, 0.2] atol=1e-14
        @test h_w(frozen, empty_state(), x_rb, 3.0) ≈ [3, 0, 4, 0, -2, 0] atol=1e-14
        x_w = [2.0, 3.0]
        @test f_w(shaping, x_w, x_rb, 0.0) == [-2.0, -6.0]
        @test σ_w(shaping, x_w, x_rb, 0.0) == B_w
        @test h_w(shaping, x_w, x_rb, 0.0) ≈ [-2, 2, 0, 0, 0, 5] atol=1e-14
    end

    body = RigidBody(1.0, Matrix{Float64}(I, 3, 3))
    x_rb = Float32[0, 0, 0, 1, 0, 0, 0, 10, 0, 0, 0, 0, 0]
    rb_state = state_view(body, x_rb)
    for wind in (constant, frozen, shaping), hook in (f_w, σ_w, h_w)
        x_w = zeros(state_dimension(wind))
        @test !applicable(hook, wind, x_w, rb_state, 0.0)
    end
    @test !applicable(wind_triangle, rb_state, zeros(6))
    @test_throws DimensionMismatch wind_triangle(zeros(11), zeros(6))
    @test_throws DimensionMismatch h_w(frozen, empty_state(), zeros(14), 0.0)
    @test_throws ArgumentError h_w(shaping, zeros(2), zeros(13), 0.0)
    @test_throws DimensionMismatch wind_triangle(zeros(12), zeros(6); rigid_body=body)
    @test wind_triangle(x_rb, zeros(Float32, 6)).v_r isa AbstractVector{Float32}
end
