classdef TestWind < matlab.unittest.TestCase
    properties (Constant)
        % Body x points east and body y points south.
        EulerState = [1; 2; 3; 0; 0; pi/2; 10; -3; 2; 0.5; -0.25; 0.75]
    end

    methods (Test)
        function constantWindTriangle(test)
            wind = aces.windModel("Constant", [2; 4; -1], [0.25; 0; -0.125]);
            model = aces.AircraftModel(RigidBody=aces.rigidbody.RigidBody(2, eye(3)), Wind=wind);
            test.verifyEmpty(model.Layout.Wind)
            states = aces.stateComponents(model, test.EulerState);
            test.verifySize(wind.drift(states.Wind, states.RigidBody, 0), [0 1])
            test.verifySize(wind.diffusion(states.Wind, states.RigidBody, 0), [0 0])
            w_gen = wind.output(states.Wind, states.RigidBody, 0);
            [v_r, omega_r] = aces.wind.windTriangle(test.EulerState, w_gen);
            test.verifyEqual(v_r, [6; -1; 3], 'AbsTol', 1e-14)
            test.verifyEqual(omega_r, [0.25; -0.25; 0.875])

            calm = aces.windModel("ConstantWind");
            test.verifyEqual(calm.output(states.Wind, states.RigidBody, 0), zeros(6,1))
        end

        function fieldUsesBodyGradient(test)
            G = [0 1 2; 3 0 4; 5 6 0];
            W = @(s,t) t*G*s;
            grad_W = @(~,t) t*G;
            fixedWing = aces.windModel("WindField", W, grad_W);
            rotation = aces.wind.WindField(W, grad_W, @aces.wind.windAngularVelocity);
            custom = aces.wind.WindField(W, grad_W, @(Phi_W,t) t*Phi_W(:,1));
            x_w = zeros(0,1);
            test.verifySize(fixedWing.drift(x_w, test.EulerState, 0), [0 1])
            test.verifySize(fixedWing.diffusion(x_w, test.EulerState, 0), [0 0])
            test.verifyEqual(fixedWing.output(x_w, test.EulerState, 0), zeros(6,1))
            test.verifyEqual(fixedWing.output(x_w, test.EulerState, 2), [16; 30; 34; -10; -12; -2], 'AbsTol', 1e-14)
            test.verifyEqual(rotation.output(x_w, test.EulerState, 2), [16; 30; 34; -3; -2; 2], 'AbsTol', 1e-14)
            test.verifyEqual(custom.output(x_w, test.EulerState, 2), [16; 30; 34; 0; -4; 24], 'AbsTol', 1e-14)
            test.verifyEqual(aces.wind.windAngularVelocity(G + G.'), zeros(3,1))
        end

        function gridInterpolatesNodalGradients(test)
            north = 0:3;
            east = [0 2];
            down = [0 1];
            [N,E,D] = ndgrid(north,east,down);
            values = cat(4, N.^2, E.*D, N+E+D);
            field = aces.wind.WindField.WindGrid(north, east, down, values);
            s = [0.5; 1; 0.25];
            % North derivative interpolates the boundary slope 1 and interior
            % slope 2. The slope of the interpolated velocity alone would be 1.
            test.verifyEqual(field.W(s, 4), [0.5; 0.25; 1.75], 'AbsTol', 1e-14)
            test.verifyEqual(field.grad_W(s, 4), [1.5 0 0; 0 0.25 1; 1 1 1], 'AbsTol', 1e-14)
            test.verifyTrue(all(isnan(field.W([-1; 1; 0], 4))))
        end

        function gridInterpolatesInSpaceAndTime(test)
            north = [-3 0 4];
            east = [1 3];
            down = [-4 0 5 8];
            times = [0 4];
            [N,E,D,T] = ndgrid(north,east,down,times);
            values = cat(5, T.*(E+2*D), T.*(3*N+4*D), T.*(5*N+6*E));
            field = aces.windModel("WindGrid", north, east, down, values, ...
                @aces.wind.windAngularVelocity, Time=times, Attitude=aces.rigidbody.UnitQuaternion());
            x_rb = [test.EulerState(1:3); sqrt(0.5); 0; 0; sqrt(0.5); test.EulerState(7:end)];
            test.verifyEqual(field.grad_W(x_rb(1:3), 2), 2*[0 1 2; 3 0 4; 5 6 0], 'AbsTol', 1e-13)
            test.verifyEqual(field.output(zeros(0,1), x_rb, 2), [16; 30; 34; -3; -2; 2], 'AbsTol', 1e-13)
        end

        function frozenFourierField(test)
            north = -2 + (0:4)*2;
            east = 1 + (0:5)*0.5;
            down = -1 + (0:3)*1.5;
            [N,E,D] = ndgrid(north,east,down);
            k = 2*pi*[1/10 -1/3 1/6];
            phase = k(1)*N + k(2)*E + k(3)*D;
            % The last component includes the down-axis Nyquist cosine.
            values = cat(4, 2+sin(phase), 3*cos(phase), sin(phase)+cos(pi*(D+1)/1.5));
            field = aces.wind.WindField.FourierWind(north, east, down, values);
            s = [1; 2; 3];
            a = k*s;
            b = pi*(s(3)+1)/1.5;
            w = [2+sin(a); 3*cos(a); sin(a)+cos(b)];
            grad_W = [cos(a); -3*sin(a); cos(a)]*k;
            grad_W(3,3) = grad_W(3,3) - pi*sin(b)/1.5;
            test.verifyEqual(field.grad_W(s, 0), grad_W, 'AbsTol', 1e-13)
            test.verifyEqual(field.W(s+[10; -3; 6], 9), w, 'AbsTol', 1e-13)
            expected = [w; grad_W(3,2); -grad_W(3,1); grad_W(2,1)];
            for t = [0 7]
                test.verifyEqual(field.output(zeros(0,1), [s; zeros(9,1)], t), expected, 'AbsTol', 1e-13)
            end
        end

        function fourierModesByAxis(test)
            north = (0:5)*2*pi/6;
            east = (0:6)*2*pi/7;
            down = (0:3)*2*pi/4;
            [N,E,D] = ndgrid(north,east,down);
            % The mixed harmonic lies on both cutoffs. Each component also
            % contains a term outside the retained range on a different axis.
            phase = N - 2*E;
            values = cat(4, 2+sin(phase)+cos(2*N), 3+cos(phase)+sin(3*E), ...
                -1+cos(2*E)+sin(D));
            field = aces.wind.WindField.FourierWind(north, east, down, values, Modes=[1 2 0]);
            s = [0.3; 0.7; 1.1];
            a = s(1) - 2*s(2);
            w = [2+sin(a); 3+cos(a); -1+cos(2*s(2))];
            grad_W = [cos(a); -sin(a); 0]*[1 -2 0];
            grad_W(3,2) = -2*sin(2*s(2));
            test.verifyEqual(field.W(s, 0), w, 'AbsTol', 1e-13)
            test.verifyEqual(field.grad_W(s, 5), grad_W, 'AbsTol', 1e-13)

            uniform = aces.windModel('FourierWind', north, east, down, values, ...
                'Modes', [0 0 0]);
            test.verifyEqual(uniform.output(zeros(0,1), test.EulerState, 2), ...
                [2; 3; -1; 0; 0; 0], 'AbsTol', 1e-13)
        end

        function rejectInvalidWindGrids(test)
            values = zeros(3,2,2,3);
            test.verifyError(@() aces.wind.WindField.WindGrid([0 0 1], 1:2, 1:2, values), ...
                'aces:InvalidWindGrid')
            test.verifyError(@() aces.wind.WindField.WindGrid(1:3, 1:2, 1:2, values, Time=[0 1]), ...
                'MATLAB:aces:wind:WindField:incorrectSize')
            test.verifyError(@() aces.wind.WindField.FourierWind([0 1 3], 1:2, 1:2, values), ...
                'aces:NonuniformWindGrid')
            test.verifyError(@() aces.wind.WindField.FourierWind(1:3, 1:2, 1:2, values, Modes=[2 0 0]), ...
                'aces:TooManyWindModes')
            test.verifyError(@() aces.wind.WindField.FourierWind(1:3, 1:2, 1:2, values, Modes=[1 0.5 0]), ...
                'MATLAB:aces:wind:WindField:FourierWind:expectedInteger')
        end

        function filterRotatesOnlyTranslationalFluctuation(test)
            B_w = [1 0 0 0 0 2; 0 2 0 0 1 0];
            wind = aces.windModel("ShapingFilterWind", [-1 1; 0 -2], B_w, ...
                [1 0; 0 1; -1 0], [0 1; 1 0; 1 1], [1; 0; 0]);
            model = aces.AircraftModel(RigidBody=aces.rigidbody.RigidBody(2, eye(3)), ...
                Controller=struct('NumStates', 1), Wind=wind, Residual=struct('NumStates', 2));
            test.verifyEqual(model.Layout.Wind, 14:15)
            test.verifyEqual(model.Layout.Residual, 16:17)
            test.verifyEqual(model.Wind.NumNoiseInputs, 6)
            x = zeros(model.NumStates, 1);
            x(model.Layout.RigidBody) = test.EulerState;
            x(model.Layout.Wind) = [2; 3];
            states = aces.stateComponents(model, x);
            test.verifyEqual(wind.drift(states.Wind, states.RigidBody, 0), [1; -6])
            test.verifyEqual(wind.diffusion(states.Wind, states.RigidBody, 0), B_w)
            test.verifyEqual(wind.output(states.Wind, states.RigidBody, 0), [-2; 2; -2; 3; 2; 5], 'AbsTol', 1e-14)
        end

        function functionMapsReceiveStateTimeAndParameters(test)
            f_w = @(x_w,x_rb,t,p) [x_w(2); p.gain*x_rb(end-5) - t];
            sigma_w = @(x_w,x_rb,t,p) [p.gain*x_w(1); x_rb(2) + t];
            h_w = @(x_w,x_rb,t,p) [p.gain*x_w; t; x_rb(end-2:end)];
            wind = aces.windModel(2, 1, f_w, sigma_w, h_w, struct('gain', 2));
            x_w = [3; -1];
            test.verifyEqual(wind.drift(x_w, test.EulerState, 4), [-1; 16])
            test.verifyEqual(wind.diffusion(x_w, test.EulerState, 4), [6; 6])
            test.verifyEqual(wind.output(x_w, test.EulerState, 4), [6; -2; 4; 0.5; -0.25; 0.75])
        end

        function equivalentAttitudes(test)
            % Same eastward heading in all four attitude representations.
            R_IB = [0 -1 0; 1 0 0; 0 0 1];
            grad_W = [0 0 0; 0 0 0; 0 2 0];
            for item = {aces.rigidbody.EulerAngles(), aces.rigidbody.UnitQuaternion(), ...
                    aces.rigidbody.RotationMatrix(), aces.rigidbody.RotationVectorAttitude()}
                attitude = item{1};
                x_rb = [test.EulerState(1:3); attitude.fromRotationMatrix(R_IB); test.EulerState(7:end)];
                field = aces.wind.WindField(@(s,~) grad_W*s, @(~,~) grad_W, Attitude=attitude);
                w_gen = field.output(zeros(0,1), x_rb, 0);
                test.verifyEqual(w_gen, [0; 0; 4; 0; -2; 0], 'AbsTol', 1e-14)

                wind = aces.wind.ShapingFilterWind(-1, ones(1,6), [1; 0; 0], ...
                    [0; 1; 0], Attitude=attitude);
                w_gen = wind.output(2, x_rb, 0);
                test.verifyEqual(w_gen, [0; 2; 0; 0; 2; 0], 'AbsTol', 1e-14)
                [v_r, omega_r] = aces.wind.windTriangle(x_rb, w_gen, Attitude=attitude);
                test.verifyEqual(v_r, [8; -3; 2], 'AbsTol', 1e-14)
                test.verifyEqual(omega_r, [0.5; -2.25; 0.75])
            end
        end

        function requireRigidBodyColumn(test)
            body = aces.rigidbody.RigidBody(2, eye(3));
            wind = aces.wind.ConstantWind();
            test.verifyError(@() wind.output(zeros(0,1), body.stateView(test.EulerState), 0), ...
                'MATLAB:aces:wind:WindModel:invalidType')
            field = aces.wind.WindField(@(s,~) s, @(~,~) eye(3));
            id = 'MATLAB:aces:rigidbody:RotationMatrix:rotationMatrix:incorrectSize';
            test.verifyError(@() field.output(zeros(0,1), test.EulerState.', 0), id)
            test.verifyError(@() aces.wind.windTriangle(test.EulerState, zeros(6,1), ...
                Attitude=aces.rigidbody.UnitQuaternion()), id)
        end

        function deterministicGust(test)
            examples = fullfile(fileparts(mfilename('fullpath')), '..', 'examples');
            test.applyFixture(matlab.unittest.fixtures.PathFixture(examples));
            wind = aces.windModel(@DecayingGust, 4);
            test.verifyEqual(wind.drift(2, test.EulerState, 0), -0.5)
            test.verifySize(wind.diffusion(2, test.EulerState, 0), [1 0])
            test.verifyEqual(wind.output(2, test.EulerState, 0), [0; 0; 2; 0; 0; 0])
        end

        function singlePrecisionInputs(test)
            wind = aces.wind.ConstantWind(single([2 4 -1]), single([0 0 1]));
            body = aces.rigidbody.RigidBody(2, eye(3));
            x_rb = zeros(body.NumStates,1,'single');
            w_gen = wind.output(zeros(0,1,'single'), x_rb, single(0));
            [v_r, omega_r] = aces.wind.windTriangle(x_rb, w_gen);
            test.verifyEqual(v_r, single([-2; -4; 1]))
            test.verifyEqual(omega_r, single([0; 0; -1]))
        end

        function invalidDimensions(test)
            test.verifyError(@() aces.wind.windTriangle(test.EulerState, zeros(7,1)), ...
                'MATLAB:aces:wind:windTriangle:incorrectSize')
            filterWind = aces.wind.ShapingFilterWind(-1, ones(1,6), ones(3,1), zeros(3,1));
            test.verifyError(@() filterWind.output([1 2], test.EulerState, 0), ...
                'MATLAB:aces:wind:ShapingFilterWind:incorrectSize')
            C = zeros(3,2);
            test.verifyError(@() aces.wind.ShapingFilterWind(eye(2), eye(2), C, C), ...
                'MATLAB:aces:wind:ShapingFilterWind:incorrectSize')
            field = aces.wind.WindField(@(s,~) s, @(~,~) eye(2));
            test.verifyError(@() field.output(zeros(0,1), test.EulerState, 0), ...
                'MATLAB:aces:wind:bodyWindGradient:incorrectSize')
            bad = aces.wind.FunctionWind(2, 1, @(x_w,~,~,~) x_w.', ...
                @(~,~,~,~) zeros(2,2), @(x_w,~,~,~) x_w);
            id = 'MATLAB:aces:wind:FunctionWind:incorrectSize';
            test.verifyError(@() bad.drift([0; 0], test.EulerState, 0), id)
            test.verifyError(@() bad.diffusion([0; 0], test.EulerState, 0), id)
            test.verifyError(@() bad.output([0; 0], test.EulerState, 0), id)
        end
    end
end
