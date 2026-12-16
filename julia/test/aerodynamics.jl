using ACES
using ACES: h_model, f_res, σ_res, h_res, aerodynamic_loads
using StaticArrays
using Test

struct TestNominalOutput{V} <: AbstractAerodynamicModel
    loads::V
end

ACES.h_model(model::TestNominalOutput, v_r, ω_r, x_aero, δ, ρ) = model.loads

struct TestResidualOutput{H} <: AbstractAerodynamicResidualModel
    output::H
end

ACES.h_res(model::TestResidualOutput, x_res, v_r, ω_r, x_aero, δ, ρ) =
    model.output(x_res, v_r, ω_r, x_aero, δ, ρ)

@testset "Aerodynamics" begin
    nominal = QuasiSteadyAerodynamics(
        (v_r, ω_r, x_aero, δ, ρ) -> -ρ * v_r,
        (v_r, ω_r, x_aero, δ, ρ) -> -ρ * ω_r,
    )
    residual = LinearAerodynamicResidual(
        reshape([-1.0], 1, 1),
        reshape([0.5], 1, 1),
        reshape(collect(1.0:6.0), 6, 1),
    )
    v_r = [3.0, 0.0, 4.0]
    ω_r = [0.1, 0.2, 0.3]
    x_aero = empty_state()
    x_res = [2.0]
    δ = [0.0]
    ρ = 2.0
    y_model = h_model(nominal, v_r, ω_r, x_aero, δ, ρ)
    @test y_model ≈ [-6.0, 0.0, -8.0, -0.2, -0.4, -0.6]
    y_res = h_res(residual, x_res, v_r, ω_r, x_aero, δ, ρ)
    @test y_res == [2.0, 4.0, 6.0, 8.0, 10.0, 12.0]
    loads = aerodynamic_loads(Aerodynamics(nominal, residual), x_aero, x_res, v_r, ω_r, δ, ρ)
    @test loads.F ≈ [-4.0, 4.0, -2.0]
    @test loads.M ≈ [7.8, 9.6, 11.4]
    @test f_res(residual, x_res, v_r, ω_r, x_aero, δ, ρ) == [-2.0]
    @test σ_res(residual, x_res, v_r, ω_r, x_aero, δ, ρ) == reshape([0.5], 1, 1)

    @testset "Zero residual and scalar type" begin
        x = empty_state(Float32)
        v = @SVector Float32[1, 2, 3]
        ω = @SVector Float32[4, 5, 6]
        correction = h_res(NoAerodynamicResidual(), x, v, ω, x, δ, 2f0)
        @test correction == zeros(Float32, 6)
        @test eltype(correction) == Float32
        result = aerodynamic_loads(Aerodynamics(nominal), x, x, v, ω, δ, 2f0)
        @test eltype(result.F) == eltype(result.M) == Float32
        @test result.F == -2f0 * v
        @test result.M == -2f0 * ω
    end

    @testset "Direct nominal and nonlinear residual outputs" begin
        direct = TestNominalOutput([1, 2, 3, 4, 5, 6])
        nonlinear = TestResidualOutput() do x_res, v_r, ω_r, x_aero, δ, ρ
            [x_res[1]^2 + 1, v_r[1], ω_r[2], x_aero[1], δ[1], ρ]
        end
        model = Aerodynamics(direct, nonlinear)
        for r in (0.0, -2.0)
            state = [7.0, r]
            result = aerodynamic_loads(model, view(state, 1:1), view(state, 2:2),
                                       v_r, ω_r, [8.0], ρ)
            @test result.F ≈ [r^2 + 2, 5.0, 3.2]
            @test result.M == [11.0, 13.0, 8.0]
            @test state == [7.0, r]
        end
    end

    @testset "Load dimensions" begin
        @test_throws DimensionMismatch LinearAerodynamicResidual(zeros(1, 1), zeros(1, 1), zeros(5, 1))
        @test_throws DimensionMismatch h_res(residual, zeros(2), v_r, ω_r, x_aero, δ, ρ)
        @test_throws DimensionMismatch h_res(NoAerodynamicResidual(), x_res, v_r, ω_r, x_aero, δ, ρ)
        for invalid in (zeros(5), zeros(6, 1))
            bad_nominal = Aerodynamics(TestNominalOutput(invalid))
            bad_residual = Aerodynamics(nominal, TestResidualOutput((args...) -> invalid))
            @test_throws DimensionMismatch aerodynamic_loads(bad_nominal, x_aero, empty_state(), v_r, ω_r, δ, ρ)
            @test_throws DimensionMismatch aerodynamic_loads(bad_residual, x_aero, x_res, v_r, ω_r, δ, ρ)
        end
    end

    air = fixed_wing_air_data((@SVector [3.0, 0.0, 4.0]))
    @test air.V == 5.0
    @test air.α ≈ atan(4, 3)
    @test air.β == 0.0
    @test fixed_wing_air_data(zeros(3)) == (V=0.0, α=0.0, β=0.0)
end
