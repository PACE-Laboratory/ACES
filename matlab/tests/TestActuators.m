classdef TestActuators < matlab.unittest.TestCase
    methods (TestClassSetup)
        function includeExample(test)
            examples = fullfile(fileparts(mfilename('fullpath')), '..', 'examples');
            test.applyFixture(matlab.unittest.fixtures.PathFixture(examples));
        end
    end

    methods (Test)
        function directPassesCommandThrough(test)
            act = aces.actuatorModel(DirectActuator=2);
            model = aces.AircraftModel(RigidBody=struct('NumStates', 13), Actuator=act);
            test.verifyEmpty(model.Layout.Actuator)
            states = aces.stateComponents(model, zeros(13,1));
            z = zeros(3,1);
            u = [0.2; -0.1];
            test.verifyEqual(act.output(states.Actuator, z, z, u), u)
            test.verifySize(act.dynamics(states.Actuator, z, z, u), [0 1])
        end

        function firstOrderChannels(test)
            act = aces.actuator.FirstOrderActuator([0.5 1]);
            z = zeros(3,1);
            x_act = [0; 0.5];
            u = [1; 1];
            test.verifyEqual(act.dynamics(x_act, z, z, u), [2; 0.5])
            test.verifyEqual(act.dynamics(x_act, z, z, x_act), zeros(2,1))
            test.verifyEqual(act.output(x_act, z, z, u), x_act)

            shared = aces.actuatorModel("FirstOrder", 0.25, 2);
            test.verifyEqual(shared.dynamics(x_act, z, z, [-1; 1]), [-4; 2])
        end

        function functionMapsReceiveAllInputs(test)
            f_act = @(x_act, v_r, omega_r, u, p) [x_act(2); p.gain*u + v_r(1) - omega_r(3)];
            h_act = @(x_act, v_r, omega_r, u, p) p.gain*x_act(1) + v_r(2) + omega_r(1) - u;
            act = aces.actuator.FunctionActuator(2, 1, f_act, h_act, struct('gain', 2));
            x_act = [3; -2];
            v_r = [10; 2; -1];
            omega_r = [1; 0; 3];
            test.verifyEqual(act.dynamics(x_act, v_r, omega_r, 4), [-2; 15])
            test.verifyEqual(act.output(x_act, v_r, omega_r, 4), 5)
        end

        function interchangeableInAircraft(test)
            f_act = @(x_act, ~, ~, u, tau) (u - x_act) / tau;
            h_act = @(x_act, ~, ~, ~, ~) x_act;
            models = {aces.actuatorModel("FirstOrderActuator", 0.5), ...
                aces.actuatorModel(1, 1, f_act, h_act, 0.5), ...
                aces.actuatorModel(@RateLimitedActuator, 0.5, 1)};
            z = zeros(3,1);
            for k = 1:numel(models)
                model = aces.AircraftModel(RigidBody=struct('NumStates', 13), Actuator=models{k});
                states = aces.stateComponents(model, [zeros(13,1); 0.25]);
                test.verifyEqual(model.Actuator.output(states.Actuator, z, z, 0.5), 0.25)
                test.verifyEqual(model.Actuator.dynamics(states.Actuator, z, z, 0.5), 0.5)
            end
        end

        function customRateLimit(test)
            act = RateLimitedActuator(0.5, 1);
            z = zeros(3,1);
            test.verifyEqual(act.dynamics(0, z, z, 5), 1)
            test.verifyEqual(act.dynamics(0, z, z, -5), -1)
        end

        function invalidCallbackDimensions(test)
            act = aces.actuator.FunctionActuator(2, 1, @(x_act,~,~,~,~) x_act', @(x_act,~,~,~,~) x_act);
            x_act = zeros(2,1);
            z = zeros(3,1);
            test.verifyError(@() act.dynamics(x_act, z, z, 1), 'aces:InvalidActuatorSignal')
            test.verifyError(@() act.output(x_act, z, z, 1), 'aces:InvalidActuatorSignal')
        end
    end
end
