classdef TestEstimators < matlab.unittest.TestCase
    methods (Test)
        function identityPreservesAllMeasurements(test)
            % Rigid-body coordinates followed by wind and residual outputs.
            y_meas = single((1:24).');
            est = aces.estimatorModel("Identity", numel(y_meas));
            model = aces.AircraftModel(RigidBody=aces.rigidbody.RigidBody(2, eye(3)), Estimator=est);
            test.verifyEmpty(model.Layout.Estimator)
            x_est = zeros(0,1,'single');
            test.verifyEqual(est.dynamics(x_est, y_meas, 0), x_est)
            test.verifyEqual(est.output(x_est, y_meas, 0), y_meas)
        end

        function statelessSelection(test)
            est = aces.estimatorModel(0, 3, 2, @(x_est, ~, ~) x_est, ...
                @(~, y_meas, ~) y_meas([3; 1]));
            x_est = zeros(0,1);
            y_meas = [3; 5; 7];
            test.verifySize(est.dynamics(x_est, y_meas, 0), [0 1])
            test.verifyEqual(est.output(x_est, y_meas, 0), [7; 3])
        end

        function feedbackUsesOnlyMeasuredInformation(test)
            f_est = @(x_est, y_meas, t) y_meas(1) + y_meas(2) - t*x_est;
            h_est = @(x_est, y_meas, t) [x_est; y_meas(3) + t];
            body = aces.rigidbody.RigidBody(2, eye(3));
            model = aces.AircraftModel(RigidBody=body, ...
                Estimator=aces.estimatorModel(1, 3, 2, f_est, h_est), ...
                Controller=aces.controllerModel("LinearStateFeedback", [2 -1], 0, [0; 0]));
            test.verifyEqual(model.Layout.Estimator, body.NumStates + 1)
            x = zeros(model.NumStates, 1);
            x(model.Layout.Estimator) = 2;
            t = 3;
            y_meas = [4; 5; 6];
            for unmeasured = [0 7]
                x(model.Layout.RigidBody(end)) = unmeasured;
                states = aces.stateComponents(model, x);
                x_est = states.Estimator;
                xhat = model.Estimator.output(x_est, y_meas, t);
                test.verifyEqual(xhat, [2; 9])
                test.verifyEqual(model.Estimator.dynamics(x_est, y_meas, t), 3)
                test.verifyEqual(model.Controller.output(states.Controller, xhat, t), 5)
            end
        end

        function incompatibleDimensions(test)
            est = aces.estimatorModel(@aces.estimation.IdentityEstimator, 2);
            id = 'MATLAB:aces:estimation:EstimatorModel:incorrectSize';
            test.verifyError(@() est.dynamics(1, [1; 2], 0), id)
            test.verifyError(@() est.output(zeros(0,1), [1 2], 0), id)

            est = aces.estimation.FunctionEstimator(2, 1, 1, ...
                @(x_est, ~, ~) x_est.', @(x_est, ~, ~) x_est);
            id = 'MATLAB:aces:estimation:FunctionEstimator:incorrectSize';
            test.verifyError(@() est.dynamics([1; 2], 0, 0), id)
            test.verifyError(@() est.output([1; 2], 0, 0), id)
        end
    end
end
