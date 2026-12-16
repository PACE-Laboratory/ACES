classdef TestActuators < matlab.unittest.TestCase
    methods (TestClassSetup)
        function includeExample(test)
            examples = fullfile(fileparts(mfilename('fullpath')), '..', 'examples');
            test.applyFixture(matlab.unittest.fixtures.PathFixture(examples));
        end
    end

    methods (Test)
        function directHasNoState(test)
            act = aces.actuator.DirectActuator(2);
            model = aces.AircraftModel(RigidBody=struct('NumStates', 13), Actuator=act);
            test.verifyTrue(act.DirectFeedthrough)
            test.verifyEmpty(model.Layout.Actuator)
            test.verifyEqual(model.NumStates, 13)
            states = aces.stateComponents(model, zeros(13,1));
            z = zeros(3,1);
            u = [0.2; -0.1];
            test.verifyEqual(act.output(states.Actuator, z, z, u), u)
            test.verifySize(act.dynamics(states.Actuator, z, z, u), [0 1])
            test.verifyError(@() act.output(states.Actuator, z, z), 'aces:MissingCommand')
        end

        function independentChannels(test)
            act = aces.actuator.FirstOrderActuator([0.5 1]);
            test.verifyEqual(act.NumStates, 2)
            test.verifyEqual(act.NumChannels, 2)
            test.verifyFalse(act.DirectFeedthrough)
            x = [0; 0.5];
            v = [20; 1; -2];
            w = [-1; 0; 3];
            test.verifyEqual(act.dynamics(x, v, w, [1; 1]), [2; 0.5])
            test.verifyEqual(act.dynamics(x, v, w, x), zeros(2,1))
            test.verifyEqual(act.output(x, v, w), x)
            test.verifyEqual(act.output(x, v, w, [-10; 30]), x)
            shared = aces.actuator.FirstOrderActuator(0.25, 2);
            test.verifyEqual(shared.dynamics(x, v, w, [-1; 1]), [-4; 2])
        end

        function functionMapsReceiveFlowAndParameters(test)
            p.gain = 2;
            f = @(x, v, w, u, p) [x(2); p.gain*u + v(1) - w(3)];
            h = @(x, v, w, u, p) p.gain*x(1) + v(2) + w(1) - u;
            act = aces.actuator.FunctionActuator(2, 1, f, h, p);
            p.gain = 100;
            x = [3; -2];
            v = [10; 2; -1];
            w = [1; 0; 3];
            test.verifyTrue(act.DirectFeedthrough)
            test.verifyEqual(act.dynamics(x, v, w, 4), [-2; 15])
            test.verifyEqual(act.output(x, v, w, 4), 5)
            test.verifyEqual(act.Parameters.gain, 2)
            test.verifyNotEqual(act.Parameters, p)
            test.verifyError(@() act.output(x, v, w), 'aces:MissingCommand')
        end

        function interchangeableInAircraft(test)
            f = @(x, ~, ~, u, tau) (u - x) / tau;
            % A nonzero command would change this probe if it leaked into h.
            h = @(x, ~, ~, u, ~) x + sum(u);
            models = {aces.actuator.FirstOrderActuator(0.5), ...
                aces.actuator.FunctionActuator(1, 1, f, h, 0.5, DirectFeedthrough=false), ...
                RateLimitedActuator(0.5, 1)};
            z = zeros(3,1);
            for k = 1:numel(models)
                model = aces.AircraftModel(RigidBody=struct('NumStates', 13), ...
                    Aerodynamics=struct('NumStates', 2), Actuator=models{k}, ...
                    Estimator=struct('NumStates', 1));
                test.verifyEqual(model.Layout.Actuator, 16)
                test.verifyEqual(model.Layout.Estimator, 17)
                x = zeros(model.NumStates, 1);
                x(model.Layout.Actuator) = 0.25;
                states = aces.stateComponents(model, x);
                act = model.Actuator;
                test.verifyFalse(isa(act, 'handle'))
                test.verifyEqual(act.output(states.Actuator, z, z), 0.25)
                test.verifyEqual(act.output(states.Actuator, z, z, 3), 0.25)
                test.verifyEqual(act.dynamics(states.Actuator, z, z, 0.5), 0.5)
                test.verifyEqual(act.dynamics(-1, z, z, -1), 0)
                test.verifyEqual(act.dynamics(states.Actuator, z, z, 0.5), 0.5)
            end
        end

        function customRateLimit(test)
            act = RateLimitedActuator(0.5, 1);
            z = zeros(3,1);
            test.verifyEqual(act.dynamics(0, z, z, 5), 1)
            test.verifyEqual(act.dynamics(0, z, z, -5), -1)
        end

        function invalidCallbackResults(test)
            z = zeros(3,1);
            x = zeros(2,1);
            id = 'aces:InvalidActuatorSignal';
            bad = aces.actuator.FunctionActuator(2, 1, @(x,~,~,~,~) x', @(x,~,~,~,~) x);
            test.verifyError(@() bad.dynamics(x, z, z, 1), id)
            test.verifyError(@() bad.output(x, z, z, 1), id)
        end

        function invalidParameters(test)
            test.verifyError(@() aces.actuator.FirstOrderActuator(0), ...
                'MATLAB:aces:actuator:FirstOrderActuator:expectedPositive')
            test.verifyError(@() aces.actuator.FirstOrderActuator([1 Inf]), ...
                'MATLAB:aces:actuator:FirstOrderActuator:expectedFinite')
            test.verifyError(@() aces.actuator.FirstOrderActuator([1 2], 2), ...
                'aces:InvalidTimeConstant')
            test.verifyError(@() aces.actuator.DirectActuator(), 'MATLAB:minrhs')
            test.verifyError(@() aces.actuator.DirectActuator(0), ...
                'MATLAB:aces:actuator:ActuatorModel:expectedPositive')
            test.verifyError(@() aces.actuator.FunctionActuator(1.5, 1, @sin, @cos), ...
                'MATLAB:aces:actuator:ActuatorModel:expectedInteger')
            test.verifyError(@() aces.actuator.FunctionActuator(1, 1, @sin, @cos, test), ...
                'aces:InvalidActuatorParameters')
        end
    end
end
