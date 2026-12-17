classdef TestActuators < matlab.unittest.TestCase
    methods (TestClassSetup)
        function includeExample(test)
            examples = fullfile(fileparts(mfilename('fullpath')), '..', 'examples');
            test.applyFixture(matlab.unittest.fixtures.PathFixture(examples));
        end
    end

    methods (Test)
        function directPassesCommandThrough(test)
            act = aces.actuator.DirectActuator(2);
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
            x = [0; 0.5];
            u = [1; 1];
            test.verifyEqual(act.dynamics(x, z, z, u), [2; 0.5])
            test.verifyEqual(act.dynamics(x, z, z, x), zeros(2,1))
            test.verifyEqual(act.output(x, z, z, u), x)

            shared = aces.actuator.FirstOrderActuator(0.25, 2);
            test.verifyEqual(shared.dynamics(x, z, z, [-1; 1]), [-4; 2])
        end

        function functionMapsReceiveAllInputs(test)
            f = @(x, v, w, u, p) [x(2); p.gain*u + v(1) - w(3)];
            h = @(x, v, w, u, p) p.gain*x(1) + v(2) + w(1) - u;
            act = aces.actuator.FunctionActuator(2, 1, f, h, struct('gain', 2));
            x = [3; -2];
            v = [10; 2; -1];
            w = [1; 0; 3];
            test.verifyEqual(act.dynamics(x, v, w, 4), [-2; 15])
            test.verifyEqual(act.output(x, v, w, 4), 5)
        end

        function interchangeableInAircraft(test)
            f = @(x, ~, ~, u, tau) (u - x) / tau;
            h = @(x, ~, ~, ~, ~) x;
            models = {aces.actuator.FirstOrderActuator(0.5), ...
                aces.actuator.FunctionActuator(1, 1, f, h, 0.5), ...
                RateLimitedActuator(0.5, 1)};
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
            act = aces.actuator.FunctionActuator(2, 1, @(x,~,~,~,~) x', @(x,~,~,~,~) x);
            x = zeros(2,1);
            z = zeros(3,1);
            test.verifyError(@() act.dynamics(x, z, z, 1), 'aces:InvalidActuatorSignal')
            test.verifyError(@() act.output(x, z, z, 1), 'aces:InvalidActuatorSignal')
        end
    end
end
