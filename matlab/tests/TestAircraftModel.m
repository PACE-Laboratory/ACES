classdef TestAircraftModel < matlab.unittest.TestCase
    methods (Test)
        function exampleLayout(test)
            model = aces.AircraftModel(RigidBody=block(13), Aerodynamics=block(0), ...
                Actuator=block(3), Estimator=block(12), Controller=block(0), ...
                Wind=block(3), Residual=block(6), Measurement=block(0));

            expected = struct('RigidBody', 1:13, 'Aerodynamics', [], ...
                'Actuator', 14:16, 'Estimator', 17:28, 'Controller', [], ...
                'Wind', 29:31, 'Residual', 32:37, 'Measurement', [], 'NumStates', 37);
            test.verifyEqual(model.Layout, expected)
            test.verifyEqual(model.NumStates, 37)

            states = aces.stateComponents(model, (1:37)');
            test.verifyEqual(states.Wind, (29:31)')
            test.verifySize(states.Controller, [0 1])
        end

        function everyBlockPopulated(test)
            model = aces.AircraftModel(RigidBody=block(13), Aerodynamics=block(1), ...
                Actuator=block(1), Estimator=block(1), Controller=block(1), ...
                Wind=block(1), Residual=block(1), Measurement=block(1));

            expected = struct('RigidBody', (1:13)', 'Aerodynamics', 14, ...
                'Actuator', 15, 'Estimator', 16, 'Controller', 17, ...
                'Wind', 18, 'Residual', 19, 'Measurement', 20);
            test.verifyEqual(aces.stateComponents(model, (1:20)'), expected)
        end

        function optionalSubsystems(test)
            body = struct('NumStates', uint8(17), 'Mass', 2);
            env = struct('NumStates', 0, 'Density', 1.2);
            model = aces.AircraftModel(RigidBody=body, Environment=env);
            test.verifyEqual(model.RigidBody, body)
            test.verifyEqual(model.Environment, env)
            test.verifyEqual(model.Layout.RigidBody, 1:17)
            test.verifyEmpty(model.Layout.Actuator)
            test.verifyEqual(model.NumStates, 17)
        end

        function invalidModels(test)
            body = block(13);
            test.verifyError(@() aces.AircraftModel(), 'aces:MissingRigidBody')
            test.verifyError(@() aces.AircraftModel(RigidBody=struct()), 'aces:InvalidSubsystem')
            test.verifyError(@() aces.AircraftModel(RigidBody=body, Environment=block(1)), ...
                'aces:StatefulEnvironment')
            test.verifyError(@() aces.AircraftModel(RigidBody=body, Actuator=block(-1)), ...
                'MATLAB:aces:stateLayout:expectedNonnegative')
        end

        function invalidStateShape(test)
            model = aces.AircraftModel(RigidBody=block(12), Wind=block(3));
            wrongSize = 'MATLAB:aces:stateComponents:incorrectSize';
            test.verifyError(@() aces.stateComponents(model, zeros(12,1)), wrongSize)
            test.verifyError(@() aces.stateComponents(model, 1:15), wrongSize)
        end
    end
end

function model = block(n)
    model.NumStates = n;
end
