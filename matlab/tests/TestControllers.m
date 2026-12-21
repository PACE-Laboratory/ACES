classdef TestControllers < matlab.unittest.TestCase
    methods (Test)
        function staticFeedbackUsesEstimate(test)
            ctrl = aces.controllerModel("LinearStateFeedback", [2 0; -1 3], [0.5 -1], [1 2]);
            model = aces.AircraftModel(RigidBody=aces.rigidbody.RigidBody(2, eye(3)), ...
                Controller=ctrl, Actuator=aces.actuatorModel(Direct=2));
            test.verifyEmpty(model.Layout.Controller)
            states = aces.stateComponents(model, zeros(model.NumStates, 1));
            x_ctrl = states.Controller;
            test.verifySize(ctrl.dynamics(x_ctrl, [2; 4], 0), [0 1])
            test.verifyEqual(ctrl.output(x_ctrl, [1; 2], 0), [0.5; -1])
            u = ctrl.output(x_ctrl, [2; 4], 0);
            test.verifyEqual(u, [-1.5; -6])
            test.verifyEqual(model.Actuator.output(states.Actuator, zeros(3,1), zeros(3,1), u), u)
        end

        function dynamicFeedbackInAircraft(test)
            ctrl = aces.control.LinearOutputFeedback(-1, 2, 3, 4, 0.5, 1);
            model = aces.AircraftModel(RigidBody=struct('NumStates', 12), ...
                Estimator=struct('NumStates', 2), Controller=ctrl, Wind=struct('NumStates', 3));
            test.verifyEqual(model.Layout.Controller, 15)
            x = zeros(model.NumStates, 1);
            x(model.Layout.Controller) = 2;
            states = aces.stateComponents(model, x);
            args = {states.Controller, 3, 0};
            test.verifyEqual(model.Controller.dynamics(args{:}), 2)
            test.verifyEqual(model.Controller.output(args{:}), 14.5)
        end

        function customMeasurementDrivesBothMaps(test)
            measure = @(xhat, t) [xhat(1) - xhat(2); xhat(3) + t];
            ctrl = aces.controllerModel("LinearOutputFeedback", ...
                [0 1; -2 -3], [1 -1; 0 2], ...
                [1 2], [-2 1], 0.5, [6 6], measure);
            xhat = [10; 2; 2];
            % y = [8; 5], so the measurement error is [2; -1].
            test.verifyEqual(ctrl.dynamics([1; -2], xhat, 3), [1; 2])
            test.verifyEqual(ctrl.output([1; -2], xhat, 3), -7.5)
        end

        function zeroStateOutputFeedback(test)
            % With no states, only the direct term and the reference remain.
            ctrl = aces.control.LinearOutputFeedback(zeros(0,0,'single'), zeros(0,2,'single'), ...
                zeros(1,0,'single'), single([-2 1]), single(0.5), single([1; 2]));
            args = {zeros(0,1,'single'), single([2; 5]), single(0)};
            test.verifyEqual(ctrl.dynamics(args{:}), zeros(0,1,'single'))
            test.verifyEqual(ctrl.output(args{:}), single(1.5))
        end

        function functionMapsReceiveAllInputs(test)
            f_ctrl = @(x_ctrl, xhat, t, p) [x_ctrl(2); p.gain*xhat - t];
            h_ctrl = @(x_ctrl, xhat, t, p) x_ctrl(1) + p.gain*xhat + t;
            ctrl = aces.controllerModel(2, 1, f_ctrl, h_ctrl, struct('gain', 2));
            test.verifyEqual(ctrl.dynamics([3; -1], 5, 2), [-1; 8])
            test.verifyEqual(ctrl.output([3; -1], 5, 2), 15)
        end

        function actuatorFeedbackThroughEstimate(test)
            ctrl = aces.controllerModel(0, 1, @(x_ctrl,~,~) x_ctrl, ...
                @(~,xhat,~) 1 + xhat(1));
            model = aces.AircraftModel(RigidBody=struct('NumStates', 12), ...
                Actuator=aces.actuator.FirstOrderActuator(0.5), Controller=ctrl);
            states = aces.stateComponents(model, [zeros(12,1); 0.25]);
            xhat = states.Actuator;
            test.verifyEqual(ctrl.output(states.Controller, xhat, 0), 1.25)
            test.verifyEqual(ctrl.output(states.Controller, 0.5, 0), 1.5)
        end

        function incompatibleDimensions(test)
            id = 'MATLAB:aces:control:LinearStateFeedback:incorrectSize';
            test.verifyError(@() aces.control.LinearStateFeedback(1, 0, [0; 0]), id)
            ctrl = aces.control.LinearStateFeedback([1 2], 0, [0; 0]);
            test.verifyError(@() ctrl.output(zeros(0,1), 1, 0), id)
            test.verifyError(@() ctrl.output(1, [1; 2], 0), ...
                'MATLAB:aces:control:ControllerModel:incorrectSize')

            id = 'MATLAB:aces:control:LinearOutputFeedback:incorrectSize';
            test.verifyError(@() aces.control.LinearOutputFeedback(-1, 2, 3, [1 2], 0, 0), id)
            ctrl = aces.control.LinearOutputFeedback(-1, [1 2], 3, [1 2], 0, [0; 0], ...
                @(xhat, ~) xhat.');
            test.verifyError(@() ctrl.dynamics(0, [1; 2], 0), id)

            ctrl = aces.control.FunctionController(2, 1, ...
                @(x_ctrl,~,~) x_ctrl.', @(x_ctrl,~,~) x_ctrl);
            id = 'MATLAB:aces:control:FunctionController:incorrectSize';
            test.verifyError(@() ctrl.dynamics([1; 2], 0, 0), id)
            test.verifyError(@() ctrl.output([1; 2], 0, 0), id)
        end
    end
end
