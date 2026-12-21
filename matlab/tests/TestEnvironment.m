classdef TestEnvironment < matlab.unittest.TestCase
    methods (Test)
        function defaultEnvironmentInAircraft(test)
            body = aces.rigidbody.RigidBody(2, eye(3));
            model = aces.AircraftModel(RigidBody=body, Environment=aces.environmentModel());
            test.verifyEqual(model.NumStates, body.NumStates)
            x_rb = zeros(body.NumStates, 1);
            x_rb(body.Layout.Position) = [100; 500; -1000];
            s = x_rb(body.Layout.Position);
            [g, rho] = model.Environment.output(s);
            test.verifyEqual(g, [0; 0; 9.81])
            test.verifyEqual(rho, 1.225)
            f_rb = body.dynamics(x_rb, zeros(3,1), zeros(3,1), g);
            test.verifyEqual(f_rb(body.Layout.Velocity), g)
        end

        function uniformFields(test)
            env = aces.environment.Environment(Gravity=aces.environment.UniformGravity(9.807), ...
                Density=aces.environment.ConstantDensity(1.1));
            test.verifyEqual(env.gravity([1; 2; 3]), [0; 0; 9.807])
            test.verifyEqual(env.density([0; 0; -8500]), 1.1)
        end

        function independentAltitudeReferences(test)
            atmosphere = aces.environment.ExponentialDensity(1.2, 500, 8500);
            env = aces.environmentModel("Environment", Density=atmosphere, h0=750);
            s = [10; 20; 250];
            test.verifyEqual(aces.environment.altitude(s), -250)
            test.verifyEqual(aces.environment.altitude(s, env.h0), 500)
            test.verifyEqual(env.density(s), 1.2)
            test.verifyEqual(env.density([0; 0; -8250]), 1.2/exp(1), 'RelTol', 1e-14)
            test.verifyEqual(atmosphere.density(9000), env.density([10; 20; -8250]))
        end

        function nasaLayers(test)
            atmosphere = aces.environment.NASAMetricAtmosphere();
            % Metric fits evaluated in decimal arithmetic, including both
            % sides of each layer transition and a site below sea level.
            h = [-100, 0, 10999, 11000, 24999, 25000, 30000];
            expected = [1.238415441590629, 1.226613787410969, ...
                0.3652013921452053, 0.3655122144802596, 0.04058736036922008, ...
                0.03994550567765420, 0.01747629496907016];
            rho = arrayfun(@(h) atmosphere.density(h), h);
            test.verifyEqual(rho, expected, 'RelTol', 1e-13)
        end

        function positionMaps(test)
            h_g = @(s) [s(2); -s(1); 9.81 + s(3)/1000];
            h_rho = @(s) 1 + (s(1) - s(2) + s(3))/1000;
            env = aces.environmentModel("Function", h_g, h_rho);
            [g, rho] = env.output([100; 50; -250]);
            test.verifyEqual(g, [50; -100; 9.56], 'AbsTol', 1e-14)
            test.verifyEqual(rho, 0.8, 'AbsTol', 1e-14)
        end

        function mixedComponents(test)
            env = aces.environment.Environment(Density=@(s) 1 + s(2)/1000, h0=250);
            [g, rho] = env.output([0; 500; -100]);
            test.verifyEqual(g, [0; 0; 9.81])
            test.verifyEqual(rho, 1.5)
            test.verifyError(@() aces.environment.Environment(Density=aces.environment.UniformGravity()), ...
                'aces:InvalidSubsystem')
        end

        function parameterLimits(test)
            env = aces.environmentModel(@aces.environment.Environment, ...
                Gravity=aces.environment.UniformGravity(0), ...
                Density=aces.environment.ExponentialDensity(0, 0, 1));
            [g, rho] = env.output([0; 0; 1000]);
            test.verifyEqual(g, zeros(3,1))
            test.verifyEqual(rho, 0)
            test.verifyError(@() aces.environment.ConstantDensity(-1), ...
                'MATLAB:validators:mustBeNonnegative')
            test.verifyError(@() aces.environment.ExponentialDensity(1, 0, 0), ...
                'MATLAB:validators:mustBePositive')
        end

        function invalidSignals(test)
            test.verifyError(@() aces.environment.altitude([1 2 3]), ...
                'MATLAB:aces:environment:altitude:incorrectSize')
            env = aces.environment.Environment(Gravity=@(~) [0 0 1], Density=@(~) -1);
            test.verifyError(@() env.gravity(zeros(3,1)), ...
                'MATLAB:aces:environment:Environment:incorrectSize')
            test.verifyError(@() env.density(zeros(3,1)), ...
                'MATLAB:aces:environment:Environment:expectedNonnegative')
        end
    end
end
