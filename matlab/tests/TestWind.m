classdef TestWind < matlab.unittest.TestCase
    properties (Constant)
        % Body x points east and body y points south.
        Body = struct('s', [1; 2; 3], 'R_IB', [0 -1 0; 1 0 0; 0 0 1], ...
            'v', [10; -3; 2], 'omega', [0.5; -0.25; 0.75])
    end

    methods (Test)
        function constantWindTriangle(test)
            wind = aces.wind.ConstantWind([2; 4; -1], [0.25; 0; -0.125]);
            model = aces.AircraftModel(RigidBody=struct('NumStates', 13), Wind=wind);
            test.verifyEmpty(model.Layout.Wind)
            states = aces.stateComponents(model, zeros(13,1));
            test.verifySize(wind.drift(states.Wind, test.Body, 0), [0 1])
            test.verifySize(wind.diffusion(states.Wind, test.Body, 0), [0 0])
            w_gen = wind.output(states.Wind, test.Body, 0);
            [v_r, omega_r] = aces.wind.windTriangle(test.Body, w_gen);
            test.verifyEqual(v_r, [6; -1; 3])
            test.verifyEqual(omega_r, [0.25; -0.25; 0.875])

            calm = aces.wind.ConstantWind();
            test.verifyEqual(calm.output(states.Wind, test.Body, 0), zeros(6,1))
        end

        function fieldUsesBodyGradient(test)
            G = [0 1 2; 3 0 4; 5 6 0];
            W = @(s,t) t*G*s;
            grad_W = @(~,t) t*G;
            fixedWing = aces.wind.FrozenWindField(W, grad_W);
            rotation = aces.wind.FrozenWindField(W, grad_W, @aces.wind.windAngularVelocity);
            x_w = zeros(0,1);
            test.verifyEqual(fixedWing.output(x_w, test.Body, 2), [16; 30; 34; -10; -12; -2])
            test.verifyEqual(rotation.output(x_w, test.Body, 2), [16; 30; 34; -3; -2; 2])
            test.verifyEqual(aces.wind.windAngularVelocity(G + G.'), zeros(3,1))
        end

        function filterRotatesOnlyTranslationalFluctuation(test)
            B_w = [1 0 0 0 0 2; 0 2 0 0 1 0];
            wind = aces.wind.ShapingFilterWind([-1 1; 0 -2], B_w, ...
                [1 0; 0 1; -1 0], [0 1; 1 0; 1 1], [1; 0; 0]);
            model = aces.AircraftModel(RigidBody=struct('NumStates', 13), ...
                Controller=struct('NumStates', 1), Wind=wind, Residual=struct('NumStates', 2));
            test.verifyEqual(model.Layout.Wind, 15:16)
            test.verifyEqual(model.Layout.Residual, 17:18)
            test.verifyEqual(model.Wind.NumNoiseInputs, 6)
            x = zeros(model.NumStates, 1);
            x(model.Layout.Wind) = [2; 3];
            states = aces.stateComponents(model, x);
            test.verifyEqual(wind.drift(states.Wind, test.Body, 0), [1; -6])
            test.verifyEqual(wind.diffusion(states.Wind, test.Body, 0), B_w)
            test.verifyEqual(wind.output(states.Wind, test.Body, 0), [-2; 2; -2; 3; 2; 5])
        end

        function functionMapsReceiveStateTimeAndParameters(test)
            f = @(x,rb,t,p) [x(2); p.gain*rb.v(1) - t];
            sigma = @(x,rb,t,p) [p.gain*x(1); rb.s(2) + t];
            h = @(x,rb,t,p) [p.gain*x; t; rb.omega];
            wind = aces.wind.FunctionWind(2, 1, f, sigma, h, struct('gain', 2));
            x_w = [3; -1];
            test.verifyEqual(wind.drift(x_w, test.Body, 4), [-1; 16])
            test.verifyEqual(wind.diffusion(x_w, test.Body, 4), [6; 6])
            test.verifyEqual(wind.output(x_w, test.Body, 4), [6; -2; 4; test.Body.omega])
        end

        function deterministicGust(test)
            examples = fullfile(fileparts(mfilename('fullpath')), '..', 'examples');
            test.applyFixture(matlab.unittest.fixtures.PathFixture(examples));
            wind = DecayingGust(4);
            test.verifyEqual(wind.drift(2, test.Body, 0), -0.5)
            test.verifySize(wind.diffusion(2, test.Body, 0), [1 0])
            test.verifyEqual(wind.output(2, test.Body, 0), [0; 0; 2; 0; 0; 0])
        end

        function invalidDimensions(test)
            C = zeros(3,2);
            test.verifyError(@() aces.wind.ShapingFilterWind(eye(2), eye(2), C, C), ...
                'MATLAB:aces:wind:ShapingFilterWind:incorrectSize')
            field = aces.wind.FrozenWindField(@(s,~) s, @(~,~) eye(2));
            test.verifyError(@() field.output(zeros(0,1), test.Body, 0), ...
                'MATLAB:aces:wind:FrozenWindField:incorrectSize')
            bad = aces.wind.FunctionWind(2, 1, @(x,~,~,~) x.', ...
                @(~,~,~,~) zeros(2,2), @(x,~,~,~) x);
            id = 'MATLAB:aces:wind:FunctionWind:incorrectSize';
            test.verifyError(@() bad.drift([0; 0], test.Body, 0), id)
            test.verifyError(@() bad.diffusion([0; 0], test.Body, 0), id)
            test.verifyError(@() bad.output([0; 0], test.Body, 0), id)
        end
    end
end
