using ACES
using ACES: f_ctrl, h_ctrl
using Test

@testset "Control" begin
    static_controller = LinearStateFeedback([2.0 0.0], [0.5], [1.0, 2.0])
    @test h_ctrl(static_controller, empty_state(), [2.0, 4.0], 0.0) == [-1.5]
    @test isempty(f_ctrl(static_controller, empty_state(), [2.0, 4.0], 0.0))
    @test_throws DimensionMismatch h_ctrl(static_controller, empty_state(), [2.0], 0.0)

    dynamic = LinearOutputFeedback([-1.0;;], [2.0;;], [3.0;;], [4.0;;], [0.5], [1.0])
    @test f_ctrl(dynamic, [2.0], [3.0], 0.0) == [2.0]
    @test h_ctrl(dynamic, [2.0], [3.0], 0.0) == [14.5]

    selected = LinearOutputFeedback(
        [-1.0;;], [2.0;;], [3.0;;], [4.0;;], [0.5], [1.0];
        measurement=(xhat, t) -> [xhat[2] + t],
    )
    @test f_ctrl(selected, [2.0], [7.0, 1.0], 2.0) == [2.0]
    @test h_ctrl(selected, [2.0], [7.0, 1.0], 2.0) == [14.5]

    functional = FunctionController(
        1,
        (x_ctrl, xhat, t) -> xhat * t - x_ctrl,
        (x_ctrl, xhat, t) -> x_ctrl + xhat * t,
    )
    @test f_ctrl(functional, [2.0], [3.0], 2.0) == [4.0]
    @test h_ctrl(functional, [2.0], [3.0], 2.0) == [8.0]
end
