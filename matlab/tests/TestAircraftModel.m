classdef TestAircraftModel < matlab.unittest.TestCase
    methods (Test)
        function exampleLayout(test)
            model = aces.AircraftModel(RigidBody=block(13), Aerodynamics=block(0), ...
                Actuator=block(3), Estimator=block(12), Controller=block(0), ...
                Wind=block(3), Residual=block(6), Measurement=block(0));

            expected.RigidBody = 1:13;
            expected.Aerodynamics = [];
            expected.Actuator = 14:16;
            expected.Estimator = 17:28;
            expected.Controller = [];
            expected.Wind = 29:31;
            expected.Residual = 32:37;
            expected.Measurement = [];
            expected.NumStates = 37;
            test.verifyEqual(model.Layout, expected)
            test.verifyEqual(aces.stateLayout(model), expected)
            test.verifyEqual(model.NumStates, 37)
            test.verifyEqual(model.NumNoiseInputs, 0)

            x = aces.initialState(model, (1:13)', Wind=[4;5;6], Aerodynamics=[]);
            test.verifyEqual(x, [(1:13)'; zeros(15,1); 4; 5; 6; zeros(6,1)])
            states = aces.stateComponents(model, x);
            test.verifySize(states.Controller, [0 1])
            test.verifyEqual(states.Wind, [4;5;6])
            test.verifyEqual(aces.initialState(model, states.RigidBody, ...
                Controller=states.Controller, Wind=states.Wind), x)
        end

        function everyBlockPopulated(test)
            % Distinct values expose permutations in packing and extraction.
            model = aces.AircraftModel(RigidBody=block(13), Aerodynamics=block(1), ...
                Actuator=block(1), Estimator=block(1), Controller=block(1), ...
                Wind=block(1,2), Residual=block(1,1), Measurement=block(1,3));
            x = aces.initialState(model, (1:13)', Measurement=20, Wind=18, ...
                Controller=17, Residual=19, Estimator=16, Actuator=15, Aerodynamics=14);
            test.verifyEqual(x, (1:20)')
            test.verifyEqual(model.NumNoiseInputs, 6)
            states = aces.stateComponents(model, x);
            test.verifyEqual(states.RigidBody, (1:13)')
            test.verifyEqual(states.Aerodynamics, 14)
            test.verifyEqual(states.Actuator, 15)
            test.verifyEqual(states.Estimator, 16)
            test.verifyEqual(states.Controller, 17)
            test.verifyEqual(states.Wind, 18)
            test.verifyEqual(states.Residual, 19)
            test.verifyEqual(states.Measurement, 20)
        end

        function optionalSubsystemsAndCustomDimensions(test)
            env = struct('NumStates', 0, 'Density', 1.2);
            for n = [12 13 17]
                body = struct('NumStates', uint8(n), 'Mass', 2);
                model = aces.AircraftModel(RigidBody=body, Environment=env);
                test.verifyEqual(model.Environment, env)
                test.verifyEqual(model.RigidBody, body)
                test.verifyEqual(model.Layout.RigidBody, 1:n)
                test.verifyEqual(model.Layout.Actuator, [])
                test.verifyEqual(model.NumStates, n)
                test.verifyEqual(model.NumNoiseInputs, 0)
                test.verifyEqual(aces.initialState(model, (1:n)'), (1:n)')
            end
        end

        function invalidModels(test)
            body = block(13);
            test.verifyError(@() aces.AircraftModel(), 'aces:MissingRigidBody')
            test.verifyError(@() aces.AircraftModel(RigidBody=struct()), 'aces:InvalidSubsystem')
            test.verifyError(@() aces.AircraftModel(RigidBody=body, Environment=block(1)), ...
                'aces:StatefulEnvironment')
            test.verifyError(@() aces.AircraftModel(RigidBody=body, Environment=block(0,1)), ...
                'aces:StatefulEnvironment')
            test.verifyError(@() aces.AircraftModel(RigidBody=body, Actuator=block(-1)), ...
                'MATLAB:aces:stateLayout:expectedNonnegative')
            test.verifyError(@() aces.AircraftModel(RigidBody=body, Measurement=block(1,0.5)), ...
                'MATLAB:aces:stateLayout:expectedInteger')
            test.verifyError(@() aces.AircraftModel(RigidBody=body, Estimator=block(2,1)), ...
                'aces:InvalidNoiseSource')
        end

        function invalidStates(test)
            model = aces.AircraftModel(RigidBody=block(12), Wind=block(3));
            rb = zeros(12,1);
            wrongSize = 'MATLAB:aces:initialState:incorrectSize';
            test.verifyError(@() aces.initialState(model, rb'), wrongSize)
            test.verifyError(@() aces.initialState(model, rb, Actuator=1), wrongSize)
            test.verifyError(@() aces.initialState(model, rb, Wind=1), wrongSize)
            test.verifyError(@() aces.initialState(model, rb, Wind=[]), wrongSize)
            test.verifyError(@() aces.initialState(model, rb, Wind=[0; NaN; 1]), ...
                'MATLAB:aces:initialState:expectedFinite')
            test.verifyError(@() aces.stateComponents(model, rb), ...
                'MATLAB:aces:stateComponents:incorrectSize')
            test.verifyError(@() aces.stateComponents(model, 1:15), ...
                'MATLAB:aces:stateComponents:incorrectSize')
        end
    end
end

function model = block(n, m)
    model.NumStates = n;
    if nargin > 1
        model.NumNoiseInputs = m;
    end
end
