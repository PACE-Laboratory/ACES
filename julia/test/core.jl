using ACES
using ACES: h_meas, h_est, simulation_drift!, simulation_diffusion!
using LinearAlgebra
using SciMLBase: ODEProblem, SDEProblem
using Test

# This module deliberately lives outside ACES and demonstrates the supported
# end-user extension pattern for an aircraft-specific model.
module TestAircraftModels
import ACES

struct CustomDimensionRigidBody <: ACES.AbstractRigidBodyModel end
ACES.state_dimension(::CustomDimensionRigidBody) = 17
function ACES.state_view(::CustomDimensionRigidBody, x_rb)
    # Five extra coordinates precede an Euler-angle rigid body.
    return (s=x_rb[6:8], R_IB=ACES.R_IB(x_rb[9:11]), v=x_rb[12:14], ω=x_rb[15:17])
end

# Use raw quaternion coordinates whose signs are lost in a rotation matrix.
struct SensorResidual <: ACES.AbstractAerodynamicResidualModel
    uses_actuator::Bool
end
ACES.state_dimension(::SensorResidual) = 0
ACES.h_res(model::SensorResidual, x_res, v_r, ω_r, x_aero, δ, ρ) =
    [model.uses_actuator ? δ[1] : 1.0, 2, 3, 4, 5, 6]

struct CoordinateWind <: ACES.AbstractWindModel end
ACES.state_dimension(::CoordinateWind) = 1
ACES.noise_dimension(::CoordinateWind) = 1
ACES.h_w(::CoordinateWind, x_w, x_rb::AbstractVector, t) =
    [x_rb[1], x_rb[4], x_w[1], x_rb[8], x_rb[end], t]
ACES.f_w(::CoordinateWind, x_w, x_rb::AbstractVector, t) = [x_rb[4] - x_w[1] + t]
ACES.σ_w(::CoordinateWind, x_w, x_rb::AbstractVector, t) = reshape([x_rb[end]], 1, 1)

"""Position-only environment used to test the top-level extension interface."""
struct PositionEnvironment <: ACES.AbstractEnvironmentModel end

ACES.environment(::PositionEnvironment, s) =
    (g=[0.0, 0.0, 2.0], ρ=exp(s[3] / 8_500.0))

struct DensityScaledForce <: ACES.AbstractAerodynamicModel end

ACES.state_dimension(::DensityScaledForce) = 0
ACES.F_model(::DensityScaledForce, v_r, ω_r, x_aero, δ, ρ) =
    [ρ * δ[1], 0.0, 0.0]
ACES.M_model(::DensityScaledForce, v_r, ω_r, x_aero, δ, ρ) = zeros(3)
ACES.f_aero(::DensityScaledForce, x_aero, v_r, ω_r, δ, ρ) =
    ACES.empty_state(eltype(x_aero))

"""One-state nominal model used to exercise the complete core state layout."""
struct StatefulForce <: ACES.AbstractAerodynamicModel end

ACES.state_dimension(::StatefulForce) = 1
ACES.F_model(::StatefulForce, v_r, ω_r, x_aero, δ, ρ) =
    zeros(eltype(x_aero), 3)
ACES.M_model(::StatefulForce, v_r, ω_r, x_aero, δ, ρ) =
    zeros(eltype(x_aero), 3)
ACES.f_aero(::StatefulForce, x_aero, v_r, ω_r, δ, ρ) = -x_aero

end

@testset "Ideal rigid-body measurement selector" begin
    request = IdealMeasurement(:rigid_body)
    for rb in (RigidBody(1.0, Matrix{Float64}(I, 3, 3)),
               RigidBody(1.0, Matrix{Float64}(I, 3, 3); attitude=EulerAngles()),
               TestAircraftModels.CustomDimensionRigidBody())
        model = AircraftModel(
            rigid_body=rb,
            aerodynamics=Aerodynamics(TestAircraftModels.StatefulForce()),
            measurement=request,
            estimator=IdentityEstimator(),
            controller=FunctionController(2, (args...) -> zeros(2), (args...) -> [0.0]),
        )
        n = state_dimension(rb)
        x = collect(1.0:state_dimension(model))
        y = @inferred h_meas(model.measurement, empty_state(), x, 0.0)
        @test y == x[state_layout(model).rigid_body]
        @test length(y) == n
        @test length(x) > n
        @test Base.mightalias(y, x)
        x[1] = -1.0
        @test y[1] == -1.0
        xhat = h_est(model.estimator, empty_state(), y, 0.0)
        @test xhat == y
        @test !Base.mightalias(xhat, x)
        @test_throws DimensionMismatch h_meas(model.measurement, empty_state(), zeros(n-1), 0.0)
        @test_throws DimensionMismatch h_meas(model.measurement, [1.0], x, 0.0)
        @test state_dimension(model.measurement) == noise_dimension(model.measurement) == 0
    end
end

@testset "Core assembly and simulation" begin
    rigid_body = RigidBody(1.0, Matrix{Float64}(I, 3, 3))
    environment_model = Environment(
        UniformGravity(0.0),
        ExponentialDensity(1.0, 0.0, 8_500.0),
    )
    aerodynamics = Aerodynamics(TestAircraftModels.DensityScaledForce())
    measurement = IdealMeasurement((x, t) -> [0.0])
    estimator = IdentityEstimator()
    controller = FunctionController(
        0,
        (x_ctrl, xhat, t) -> empty_state(eltype(x_ctrl)),
        (x_ctrl, xhat, t) -> [1.0],
    )

    aircraft = AircraftModel(
        rigid_body=rigid_body,
        environment=environment_model,
        wind=ConstantWind(),
        aerodynamics=aerodynamics,
        actuator=nothing,
        measurement=measurement,
        estimator=estimator,
        controller=controller,
    )

    x_rb = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    x0 = initial_state(aircraft; x_rb=x_rb)
    @test state_dimension(aircraft) == 13
    @test length(state_layout(aircraft)) == 13
    @test state_layout(aircraft).actuator == 14:13
    @test state_components(aircraft, x0).x_rb == x_rb
    @test isnothing(validate(aircraft, x0))
    @test_throws DimensionMismatch validate(aircraft, x0[1:end-1])
    nonfinite_x0 = copy(x0)
    nonfinite_x0[1] = NaN
    @test_throws ArgumentError validate(aircraft, nonfinite_x0)

    signals = simulation_signals(aircraft, x0, 0.0)
    @test signals.u == [1.0]
    @test signals.δ == signals.u
    @test signals.y_meas == [0.0]
    @test signals.xhat == [0.0]
    @test signals.F == [1.0, 0.0, 0.0]

    dx = similar(x0)
    simulation_drift!(dx, x0, aircraft, 0.0)
    @test dx[8:10] == [1.0, 0.0, 0.0]

    deterministic_problem = simulation_problem(aircraft, x0, (0.0, 0.01))
    @test deterministic_problem isa ODEProblem
    solution = simulate(aircraft, x0, (0.0, 0.01); abstol=1e-9, reltol=1e-9)
    @test solution.t[end] == 0.01

    @testset "Wind receives the full rigid-body block" begin
        model = AircraftModel(;
            rigid_body, wind=TestAircraftModels.CoordinateWind(), aerodynamics,
            measurement, estimator, controller,
        )
        raw = [1.0, 2, 3, -1, 0, 0, 0, 8, 0, 0, 0, 0, 13]
        x = initial_state(model; x_rb=raw, x_w=[4.0])
        signals = simulation_signals(model, x, 2.0)
        @test signals.ϖ == [1, -1, 4, 8, 13, 2]
        @test signals.rb_state.R_IB ≈ I
        @test signals.v_r == [7, 1, -4]
        @test signals.ω_r == [-8, -13, 11]
        rows = state_layout(model).wind
        derivative = similar(x)
        diffusion = zeros(length(x), 1)
        simulation_drift!(derivative, x, model, 2.0)
        simulation_diffusion!(diffusion, x, model, 2.0)
        @test derivative[rows] == [-3]
        @test diffusion[rows, 1] == [13]
        @test x == [raw; 4.0]
    end

    @testset "Wind uses the selected rigid-body layout" begin
        body = TestAircraftModels.CustomDimensionRigidBody()
        raw = [zeros(5); 1; 2; 3; 0; 0; π/2; 10; zeros(5)]
        field = FrozenWindField((s, t) -> s, (s, t) -> zeros(3, 3))
        filter = ShapingFilterWind(
            fill(-1.0, 1, 1), zeros(1, 6), reshape([1.0, 0, 0], 3, 1), zeros(3, 1),
        )
        for (wind, x_w, expected) in ((field, empty_state(), [1, 2, 3]), (filter, [2.0], [0, 2, 0]))
            model = AircraftModel(; rigid_body=body, wind, aerodynamics, measurement, estimator, controller)
            x = initial_state(model; x_rb=raw, x_w)
            signals = simulation_signals(model, x, 0.0)
            @test signals.ϖ ≈ [expected; zeros(3)] atol=1e-14
            relative = ACES.wind_triangle(raw, signals.ϖ; rigid_body=body)
            @test signals.v_r ≈ [10 - expected[2], expected[1], -expected[3]] atol=1e-14
            @test relative.v_r == signals.v_r
        end
    end

    @testset "Measurement and estimator vector contracts" begin
        assemble(measurement, estimator) = AircraftModel(;
            rigid_body, aerodynamics, measurement, estimator, controller,
        )
        scalar_sensor = IdealMeasurement((x, t) -> x[1])
        @test_throws ArgumentError validate(assemble(scalar_sensor, estimator), x0)
        scalar_feedback = FunctionEstimator(0, (args...) -> empty_state(), (args...) -> 1.0)
        @test_throws ArgumentError validate(assemble(measurement, scalar_feedback), x0)
        short_drift = FunctionEstimator(2, (args...) -> [1.0], (x_est, y_meas, t) -> y_meas)
        model = assemble(measurement, short_drift)
        @test_throws DimensionMismatch validate(model, initial_state(model; x_rb))
    end

    @testset "Estimator inputs come from measurements" begin
        # The first channel is an exact rate. The second includes colored error.
        rate_measurement = OrnsteinUhlenbeckMeasurement(
            1.0, reshape([0.0, 0.1], 2, 1), (x, t) -> [x[11], x[12]],
        )
        rate_estimator = FunctionEstimator(
            1,
            (x_est, y_meas, t) -> [y_meas[1] + y_meas[2] - x_est[1]],
            (x_est, y_meas, t) -> [x_est[1], y_meas[2]],
        )
        model = AircraftModel(
            rigid_body=rigid_body,
            aerodynamics=aerodynamics,
            measurement=rate_measurement,
            estimator=rate_estimator,
            controller=controller,
        )
        x = initial_state(model; x_rb=x_rb, x_est=[1.0], x_meas=[0.0, 0.5])
        x[11:12] .= [2.0, 3.0]
        for unmeasured_rate in (0.0, 7.0)
            x[13] = unmeasured_rate
            measured = simulation_signals(model, x, 0.0)
            @test measured.y_meas == [2.0, 3.5]
            @test measured.xhat == [1.0, 3.5]
            derivative = similar(x)
            simulation_drift!(derivative, x, model, 0.0)
            @test derivative[state_layout(model).estimator] == [4.5]
        end
    end

    @testset "Ideal feedback with stateless wind" begin
        wind = ConstantWind([5.0, -2.0, 0.5])
        full_measurement = IdealMeasurement()
        state_only = FunctionEstimator(
            0,
            (x_est, y_meas, t) -> empty_state(eltype(x_est)),
            (x_est, y_meas, t) -> y_meas[1:end-12],
        )
        for feedback in (IdentityEstimator(), state_only)
            model = AircraftModel(
                rigid_body=rigid_body,
                wind=wind,
                aerodynamics=aerodynamics,
                measurement=full_measurement,
                estimator=feedback,
                controller=controller,
            )
            x = initial_state(model; x_rb=x_rb)
            @test isempty(state_components(model, x).x_w)
            measured = simulation_signals(model, x, 0.0)
            @test measured.y_meas == [x; wind.w; zeros(9)]
            @test measured.xhat == (feedback isa IdentityEstimator ? measured.y_meas : x)
        end
    end

    @testset "Full ideal measurement and residual causality" begin
        @test_throws ArgumentError h_meas(IdealMeasurement(), empty_state(), x_rb, 0.0)
        for actuator in (nothing, DirectActuator(), FirstOrderActuator(0.5)), uses_actuator in (false, true)
            model = AircraftModel(;
                rigid_body, actuator, controller, estimator,
                wind=TestAircraftModels.CoordinateWind(),
                aerodynamics=Aerodynamics(aerodynamics.nominal, TestAircraftModels.SensorResidual(uses_actuator)),
                measurement=IdealMeasurement(),
            )
            x = initial_state(model; x_rb, x_w=[3.0], x_act=actuator isa FirstOrderActuator ? [7.0] : Float64[])
            if uses_actuator && !(actuator isa FirstOrderActuator)
                @test_throws ArgumentError simulation_signals(model, x, 2.0)
                continue
            end
            signals = simulation_signals(model, x, 2.0)
            y_res = [uses_actuator ? 7.0 : 1.0, 2, 3, 4, 5, 6]
            expected = [x; 0; 1; 3; 0; 0; 2; y_res]
            @test signals.y_meas == signals.xhat == expected
            @test h_meas(model.measurement, empty_state(), x, 2.0) == expected
            @test signals.M == y_res[4:6]
            @test signals.F[1] ≈ signals.ρ * signals.δ[1] + y_res[1]
        end
    end

    @testset "Position-only environment" begin
        position_aircraft = AircraftModel(
            rigid_body=rigid_body,
            environment=TestAircraftModels.PositionEnvironment(),
            wind=ConstantWind(),
            aerodynamics=aerodynamics,
            actuator=nothing,
            measurement=measurement,
            estimator=estimator,
            controller=controller,
        )
        position_x0 = copy(x0)
        position_x0[1:3] .= [100.0, 500.0, -8_500.0]
        @test isnothing(validate(position_aircraft, position_x0; t=3.0))
        for t in (0.0, 3.0)
            position_signals = simulation_signals(position_aircraft, position_x0, t)
            @test position_signals.g == [0.0, 0.0, 2.0]
            @test position_signals.ρ ≈ exp(-1)
            @test position_signals.F ≈ [exp(-1), 0.0, 0.0]
            position_dx = similar(position_x0)
            simulation_drift!(position_dx, position_x0, position_aircraft, t)
            @test position_dx[8:10] ≈ [exp(-1), 0.0, 2.0]
        end
        @test simulation_signals(position_aircraft, x0, 3.0).ρ == 1.0
    end

    colored_measurement = OrnsteinUhlenbeckMeasurement(
        0.5,
        reshape([0.1], 1, 1),
        (x, t) -> [0.0],
    )
    stochastic_aircraft = AircraftModel(
        rigid_body=rigid_body,
        environment=environment_model,
        wind=ConstantWind(),
        aerodynamics=aerodynamics,
        actuator=nothing,
        measurement=colored_measurement,
        estimator=estimator,
        controller=controller,
    )
    stochastic_x0 = initial_state(stochastic_aircraft; x_rb=x_rb)
    @test isnothing(validate(stochastic_aircraft, stochastic_x0))
    stochastic_problem =
        simulation_problem(stochastic_aircraft, stochastic_x0, (0.0, 0.01))
    @test stochastic_problem isa SDEProblem
    G = zeros(length(stochastic_x0), noise_dimension(stochastic_aircraft))
    simulation_diffusion!(G, stochastic_x0, stochastic_aircraft, 0.0)
    @test G[state_layout(stochastic_aircraft).measurement, :] ≈
          reshape([0.2], 1, 1)
    stochastic_solution = simulate(
        stochastic_aircraft,
        stochastic_x0,
        (0.0, 0.01);
        abstol=1e-4,
        reltol=1e-4,
    )
    @test stochastic_solution.t[end] == 0.01

    # Ideal feedback of the single actuator state through the estimator.
    actuator_measurement = IdealMeasurement((x, t) -> x[end:end])
    actuator_controller = FunctionController(
        0,
        (x_ctrl, xhat, t) -> empty_state(eltype(x_ctrl)),
        (x_ctrl, xhat, t) -> [1.0 + xhat[1]],
    )
    actuated_aircraft = AircraftModel(
        rigid_body=rigid_body,
        environment=environment_model,
        wind=ConstantWind(),
        aerodynamics=aerodynamics,
        actuator=FirstOrderActuator(0.5),
        measurement=actuator_measurement,
        estimator=estimator,
        controller=actuator_controller,
    )
    actuated_x0 = initial_state(actuated_aircraft; x_rb=x_rb, x_act=[0.25])
    actuated_signals = simulation_signals(actuated_aircraft, actuated_x0, 0.0)
    @test actuated_signals.xhat == [0.25]
    @test actuated_signals.δ == [0.25]
    @test actuated_signals.u == [1.25]

    # Exercise every state and noise block at once. Distinct initial values
    # make the invariant flat-state order visible without relying only on
    # ranges whose neighboring zero-dimensional blocks can share endpoints.
    ordered_aerodynamics = Aerodynamics(
        TestAircraftModels.StatefulForce(),
        LinearAerodynamicResidual(
            reshape([-1.0], 1, 1),
            reshape([0.2], 1, 1),
            reshape(collect(1.0:6.0), 6, 1),
        ),
    )
    ordered_wind = ShapingFilterWind(
        reshape([-1.0], 1, 1),
        reshape([0.1], 1, 1),
        zeros(3, 1),
        zeros(3, 1),
    )
    ordered_measurement = OrnsteinUhlenbeckMeasurement(
        1.0,
        reshape([0.3], 1, 1),
        (x, t) -> [0.0],
    )
    ordered_estimator = FunctionEstimator(
        1,
        (x_est, y_meas, t) -> -x_est,
        (x_est, y_meas, t) -> copy(x_est),
    )
    ordered_controller = FunctionController(
        1,
        (x_ctrl, xhat, t) -> xhat - x_ctrl,
        (x_ctrl, xhat, t) -> x_ctrl - xhat,
    )
    ordered_aircraft = AircraftModel(
        rigid_body=rigid_body,
        environment=environment_model,
        wind=ordered_wind,
        aerodynamics=ordered_aerodynamics,
        actuator=FirstOrderActuator(0.5),
        measurement=ordered_measurement,
        estimator=ordered_estimator,
        controller=ordered_controller,
    )
    ordered_x0 = initial_state(
        ordered_aircraft;
        x_rb=x_rb,
        x_aero=[14.0],
        x_act=[15.0],
        x_est=[16.0],
        x_ctrl=[17.0],
        x_w=[18.0],
        x_res=[19.0],
        x_meas=[20.0],
    )
    ordered_layout = state_layout(ordered_aircraft)
    @test ordered_layout.rigid_body == 1:13
    @test ordered_layout.aerodynamics == 14:14
    @test ordered_layout.actuator == 15:15
    @test ordered_layout.estimator == 16:16
    @test ordered_layout.controller == 17:17
    @test ordered_layout.wind == 18:18
    @test ordered_layout.residual == 19:19
    @test ordered_layout.measurement == 20:20
    @test ordered_x0[14:20] == collect(14.0:20.0)

    ordered_states = state_components(ordered_aircraft, ordered_x0)
    @test ordered_states.x_aero == [14.0]
    @test ordered_states.x_act == [15.0]
    @test ordered_states.x_est == [16.0]
    @test ordered_states.x_ctrl == [17.0]
    @test ordered_states.x_w == [18.0]
    @test ordered_states.x_res == [19.0]
    @test ordered_states.x_meas == [20.0]

    ordered_dx = similar(ordered_x0)
    simulation_drift!(ordered_dx, ordered_x0, ordered_aircraft, 0.0)
    # Unit mass and inertia, zero gravity and angular rate, zero nominal loads.
    @test ordered_dx[8:10] == [19.0, 38.0, 57.0]
    @test ordered_dx[11:13] == [76.0, 95.0, 114.0]
    @test ordered_dx[ordered_layout.aerodynamics] == [-14.0]
    @test ordered_dx[ordered_layout.actuator] == [-28.0]
    @test ordered_dx[ordered_layout.estimator] == [-16.0]
    @test ordered_dx[ordered_layout.controller] == [-1.0]
    @test ordered_dx[ordered_layout.wind] == [-18.0]
    @test ordered_dx[ordered_layout.residual] == [-19.0]
    @test ordered_dx[ordered_layout.measurement] == [-20.0]

    ordered_G = zeros(
        state_dimension(ordered_aircraft),
        noise_dimension(ordered_aircraft),
    )
    simulation_diffusion!(ordered_G, ordered_x0, ordered_aircraft, 0.0)
    @test ordered_G[ordered_layout.wind, 1:1] == reshape([0.1], 1, 1)
    @test ordered_G[ordered_layout.residual, 2:2] == reshape([0.2], 1, 1)
    @test ordered_G[ordered_layout.measurement, 3:3] == reshape([0.3], 1, 1)
end
