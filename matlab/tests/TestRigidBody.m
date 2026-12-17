classdef TestRigidBody < matlab.unittest.TestCase
    methods (Test)
        function eulerKinematics(test)
            body = aces.rigidbody.RigidBody(2, eye(3));
            attitude = body.Attitude;
            test.verifyClass(attitude, 'aces.rigidbody.EulerAngles')
            test.verifyTrue(isa(attitude, 'aces.rigidbody.AttitudeRepresentation'))
            test.verifyEqual(attitude.NumCoordinates, 3)

            % At 60 degrees of pitch a body z rate couples roll and yaw.
            Theta = [0; pi/3; 0];
            R = [1/2 0 sqrt(3)/2; 0 1 0; -sqrt(3)/2 0 1/2];
            test.verifyEqual(attitude.toRotationMatrix(Theta), R, 'AbsTol', 1e-14)
            test.verifyEqual(attitude.fromRotationMatrix(R), Theta, 'AbsTol', 1e-14)
            test.verifyEqual(attitude.kinematics(Theta, [0; 0; 1]), ...
                [sqrt(3); 0; 2], 'AbsTol', 1e-14)
        end

        function quaternionKinematics(test)
            attitude = aces.rigidbody.UnitQuaternion();
            % A 120-degree rotation about [1; 1; 1] cycles the axes.
            q = [1; 1; 1; 1]/2;
            R = [0 0 1; 1 0 0; 0 1 0];
            test.verifyEqual(attitude.toRotationMatrix(-3*q), R, 'AbsTol', 1e-14)
            test.verifyEqual(attitude.fromRotationMatrix(R), q, 'AbsTol', 1e-14)
            omega = [2; -1; 3];
            qdot = attitude.kinematics(q, omega);
            test.verifyEqual(qdot, [-1; 1.5; -0.5; 0])
            test.verifyEqual(q.'*qdot, 0)
            test.verifyEqual(attitude.kinematics(-q, omega), -qdot)
            test.verifyError(@() attitude.toRotationMatrix(zeros(4,1)), 'aces:ZeroQuaternion')
        end

        function attitudeConversions(test)
            euler = aces.rigidbody.EulerAngles();
            quaternion = aces.rigidbody.UnitQuaternion();
            test.verifyEqual(euler.convertTo(quaternion, zeros(3,1)), [1; 0; 0; 0])
            for yaw = [pi/2, pi - 1e-10, pi + 1e-10]
                Theta = [0; 0; yaw];
                q = euler.convertTo(quaternion, Theta);
                test.verifyGreaterThanOrEqual(q(1), 0)
                test.verifyEqual(norm(q), 1, 'AbsTol', 1e-14)
                angles = quaternion.convertTo(euler, -q);
                test.verifyEqual(euler.toRotationMatrix(angles), ...
                    euler.toRotationMatrix(Theta), 'AbsTol', 1e-14)
            end

            % Exact half-turn with two equally large axis components.
            R = single([0 -1 0; -1 0 0; 0 0 -1]);
            q = quaternion.fromRotationMatrix(R);
            test.verifyClass(q, 'single')
            test.verifyEqual(q, single([0; 1; -1; 0]/sqrt(2)), 'AbsTol', 2*eps('single'))
            test.verifyEqual(quaternion.toRotationMatrix(q), R, 'AbsTol', 4*eps('single'))
        end

        function rotationMatrixKinematics(test)
            matrix = aces.rigidbody.RotationMatrix();
            R = single([0 -1 0; 1 0 0; 0 0 1]);
            coordinates = matrix.fromRotationMatrix(R);
            test.verifyEqual(coordinates, single([0; 1; 0; -1; 0; 0; 0; 0; 1]))
            test.verifyEqual(matrix.toRotationMatrix(coordinates), R)

            omega = single([2; -1; 3]);
            Rdot = reshape(matrix.kinematics(coordinates, omega), 3, 3);
            test.verifyEqual(Rdot, R * aces.so3.hat(omega))
            test.verifyEqual(R.'*Rdot + Rdot.'*R, zeros(3,'single'))
        end

        function rotationMatrixConversions(test)
            matrix = aces.rigidbody.RotationMatrix();
            euler = aces.rigidbody.EulerAngles();
            quat = aces.rigidbody.UnitQuaternion();
            for pitch = [0.2, pi/2]
                Theta = [0.3; pitch; -0.5];
                coordinates = euler.convertTo(matrix, Theta);
                R = euler.toRotationMatrix(Theta);
                test.verifyEqual(coordinates, R(:))
                angles = matrix.convertTo(euler, coordinates);
                test.verifyEqual(euler.toRotationMatrix(angles), R, 'AbsTol', 1e-14)
                q = matrix.convertTo(quat, coordinates);
                test.verifyEqual(quat.convertTo(matrix, q), coordinates, 'AbsTol', 1e-14)
            end
        end

        function stateIndicesAndDynamics(test)
            MoI = diag([2 3 4]);
            eulerBody = aces.rigidbody.RigidBody(2, MoI);
            Theta = [0.3; -0.4; 0.5];
            s = [1; 2; -3];
            nu = [10; 1; -2; 0.1; 0.2; 0.3];
            F = [2; 4; 6];
            M = [1; 2; 3];
            g = [0; 0; 9.81];
            reference = eulerBody.dynamics([s; Theta; nu], F, M, g);
            attitudes = {eulerBody.Attitude, aces.rigidbody.UnitQuaternion(), ...
                aces.rigidbody.RotationMatrix()};
            counts = [12 13 18];
            for k = 1:numel(attitudes)
                body = aces.rigidbody.RigidBody(2, MoI, Attitude=attitudes{k});
                model = aces.AircraftModel(RigidBody=body, Estimator=struct('NumStates', 1));
                n = counts(k);
                test.verifyEqual(model.Layout.RigidBody, 1:n)
                test.verifyEqual(model.Layout.Estimator, n+1)
                idx = body.Layout;
                test.verifyEqual(model.Layout.RigidBody(idx.Attitude), 4:n-6)
                coordinates = eulerBody.Attitude.convertTo(body.Attitude, Theta);
                x_rb = [s; coordinates; nu];
                test.verifyEqual(x_rb(idx.Position), s)
                test.verifyEqual(x_rb(idx.Velocity), nu(1:3))
                test.verifyEqual(x_rb(idx.AngularVelocity), nu(4:6))

                xdot = body.dynamics(x_rb, F, M, g);
                physical = [idx.Position idx.Velocity idx.AngularVelocity];
                test.verifyEqual(xdot(physical), reference([1:3 7:12]), 'AbsTol', 1e-13)
                J_eta = body.kinematicsMatrix([s; coordinates]);
                test.verifyEqual(xdot(1:n-6), J_eta*nu, 'AbsTol', 1e-14)
            end
        end

        function aircraftAndWind(test)
            body = aces.rigidbody.RigidBody(2, eye(3));
            wind = aces.wind.ConstantWind([0; 4; 0], [0; 0; 0.25]);
            model = aces.AircraftModel(RigidBody=body, Wind=wind, Estimator=struct('NumStates', 1));
            test.verifyEqual(model.Layout.RigidBody, 1:12)
            test.verifyEqual(model.Layout.Estimator, 13)

            % Point east with a 4 m/s tailwind.
            x = [1; 2; -3; 0; 0; pi/2; 20; 0; 0; 1; 2; 3; 0];
            states = aces.stateComponents(model, x);
            state = model.RigidBody.stateView(states.RigidBody);
            test.verifyEqual(state.s, [1; 2; -3])
            w_gen = wind.output(states.Wind, state, 0);
            [v_r, omega_r] = aces.wind.windTriangle(state, w_gen);
            test.verifyEqual(v_r, [16; 0; 0], 'AbsTol', 1e-14)
            test.verifyEqual(omega_r, [1; 2; 2.75])
        end

        function loadedMotion(test)
            body = aces.rigidbody.RigidBody(2, diag([2 3 4]));
            % A 90-degree roll puts gravity along body y and body y along down.
            eta = [0; 0; 0; pi/2; 0; 0];
            nu = [2; -1; 3; 1; 2; -1];
            F = [2; 4; 6];
            M = [1; 2; 3];
            g = [0; 0; 10];
            xdot = body.dynamics([eta; nu], F, M, g);
            test.verifyEqual(xdot(1:6), [2; -3; -1; 1; 1; 2], 'AbsTol', 1e-14)
            % The transport term is [-5; 5; 5] and the gyroscopic moment is [2; -2; -2].
            test.verifyEqual(xdot(7:12), [-4; 17; 8; 1.5; 0; 0.25], 'AbsTol', 1e-14)
            test.verifyEqual(body.massMatrix(), diag([2 2 2 2 3 4]))
        end

        function freeMotionConservesMomentum(test)
            MoI = [3 0 -1; 0 4 0; -1 0 5];
            body = aces.rigidbody.RigidBody(2, MoI);
            Theta = [0.4; -0.5; 0.3];
            v = [3; -1; 2];
            omega = [0.7; 0.2; -0.5];
            eta = [zeros(3,1); Theta];
            z = zeros(3,1);
            xdot = body.dynamics([eta; v; omega], z, z, z);
            J_eta = body.kinematicsMatrix(eta);
            test.verifyEqual(xdot(1:6), J_eta * [v; omega], 'AbsTol', 1e-14)

            % Differentiate the rotation along the computed attitude rates.
            R = body.Attitude.toRotationMatrix(Theta);
            h = 1e-5;
            step = h * xdot(4:6);
            Rdot = (body.Attitude.toRotationMatrix(Theta + step) - ...
                    body.Attitude.toRotationMatrix(Theta - step)) / (2*h);
            test.verifyEqual(Rdot, R * aces.so3.hat(omega), 'AbsTol', 1e-10)
            test.verifyEqual(Rdot*v + R*xdot(7:9), z, 'AbsTol', 1e-9)
            test.verifyEqual(Rdot*MoI*omega + R*MoI*xdot(10:12), z, 'AbsTol', 1e-9)
        end

        function rotationsAndPrincipalAngles(test)
            attitude = aces.rigidbody.EulerAngles();
            for pitch = [-0.3, 2.1, pi/2 - 1e-7, -pi/2 + 1e-7]
                R = attitude.toRotationMatrix([0.7; pitch; -0.8]);
                test.verifyEqual(R.'*R, eye(3), 'AbsTol', 1e-14)
                test.verifyEqual(det(R), 1, 'AbsTol', 1e-14)
                angles = attitude.fromRotationMatrix(R);
                test.verifyLessThanOrEqual(abs(angles(2)), pi/2)
                test.verifyEqual(attitude.toRotationMatrix(angles), R, 'AbsTol', 1e-14)
            end
        end

        function gimbalLock(test)
            body = aces.rigidbody.RigidBody(1, eye(3));
            quaternion = aces.rigidbody.UnitQuaternion();
            z = zeros(3,1);
            for pitch = [-pi/2, pi/2]
                x_rb = [z; 0.7; pitch; -0.8; z; z];
                state = body.stateView(x_rb);
                q = body.Attitude.convertTo(quaternion, x_rb(4:6));
                angles = quaternion.convertTo(body.Attitude, q);
                test.verifyEqual(angles(3), 0)
                test.verifyEqual(body.Attitude.toRotationMatrix(angles), state.R_IB, 'AbsTol', 1e-14)
                test.verifyEqual(norm(quaternion.kinematics(q, [0; 1; 0])), 0.5, 'AbsTol', 1e-14)
                test.verifyError(@() body.kinematicsMatrix(x_rb(1:6)), 'aces:SingularEulerRates')
                test.verifyError(@() body.dynamics(x_rb, z, z, z), 'aces:SingularEulerRates')
            end
        end

        function rotationValidationAtConversion(test)
            matrix = aces.rigidbody.RotationMatrix();
            targets = {aces.rigidbody.EulerAngles(), aces.rigidbody.UnitQuaternion(), matrix};
            for k = 1:numel(targets)
                target = targets{k};
                test.verifyError(@() target.fromRotationMatrix(diag([1 1 -1])), ...
                    'aces:InvalidRotation')
            end

            % Intermediate solver states may drift off SO(3).
            R = diag([1 1 1+1e-6]);
            test.verifyEqual(matrix.toRotationMatrix(R(:)), R)
        end

        function invalidInputs(test)
            test.verifyError(@() aces.rigidbody.RigidBody(0, eye(3)), ...
                'MATLAB:aces:rigidbody:RigidBody:expectedPositive')
            test.verifyError(@() aces.rigidbody.RigidBody(1, [1 1 0; 0 1 0; 0 0 1]), ...
                'aces:InvalidInertia')
            test.verifyError(@() aces.rigidbody.RigidBody(1, diag([1 1 0])), 'aces:InvalidInertia')
            body = aces.rigidbody.RigidBody(1, eye(3));
            test.verifyError(@() body.stateView(zeros(13,1)), ...
                'MATLAB:aces:rigidbody:RigidBody:stateView:incorrectSize')
            test.verifyError(@() body.Attitude.toRotationMatrix(zeros(4,1)), ...
                'MATLAB:aces:rigidbody:EulerAngles:toRotationMatrix:incorrectSize')
            matrix = aces.rigidbody.RotationMatrix();
            test.verifyError(@() matrix.toRotationMatrix(eye(3)), ...
                'MATLAB:aces:rigidbody:RotationMatrix:toRotationMatrix:incorrectSize')
            test.verifyError(@() matrix.fromRotationMatrix(zeros(9,1)), ...
                'MATLAB:aces:so3:mustBeRotationMatrix:incorrectSize')
        end
    end
end
