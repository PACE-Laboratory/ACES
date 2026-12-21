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
            R_IB = [1/2 0 sqrt(3)/2; 0 1 0; -sqrt(3)/2 0 1/2];
            test.verifyEqual(attitude.toRotationMatrix(Theta), R_IB, 'AbsTol', 1e-14)
            test.verifyEqual(attitude.fromRotationMatrix(R_IB), Theta, 'AbsTol', 1e-14)
            test.verifyEqual(attitude.kinematics(Theta, [0; 0; 1]), ...
                [sqrt(3); 0; 2], 'AbsTol', 1e-14)
        end

        function rotationVectorRates(test)
            % A quarter-turn about down followed by a body roll.
            attitude = aces.rigidbody.RotationVectorAttitude();
            R_IB = [0 -1 0; 1 0 0; 0 0 1];
            phi = attitude.fromRotationMatrix(R_IB);
            test.verifyEqual(attitude.toRotationMatrix(phi), R_IB, 'AbsTol', 1e-14)
            test.verifyEqual(attitude.kinematics(phi, [1; 0; 0]), ...
                [pi/4; pi/4; 0], 'AbsTol', 1e-14)
            test.verifyEqual(attitude.rateMatrix(zeros(3,1)), eye(3))
            test.verifyError(@() attitude.rateMatrix([0; 0; 2*pi]), 'aces:SingularJacobian')
        end

        function quaternionKinematics(test)
            attitude = aces.rigidbody.UnitQuaternion();
            % A 120-degree rotation about [1; 1; 1] cycles the axes.
            q_IB = [1; 1; 1; 1]/2;
            R_IB = [0 0 1; 1 0 0; 0 1 0];
            test.verifyEqual(attitude.toRotationMatrix(-3*q_IB), R_IB, 'AbsTol', 1e-14)
            test.verifyEqual(attitude.fromRotationMatrix(R_IB), q_IB, 'AbsTol', 1e-14)
            omega = [2; -1; 3];
            q_IB_dot = attitude.kinematics(q_IB, omega);
            test.verifyEqual(q_IB_dot, [-1; 1.5; -0.5; 0])
            test.verifyEqual(q_IB.'*q_IB_dot, 0)
            test.verifyEqual(attitude.kinematics(-q_IB, omega), -q_IB_dot)
            test.verifyError(@() attitude.toRotationMatrix(zeros(4,1)), 'aces:ZeroQuaternion')
        end

        function attitudeConversions(test)
            euler = aces.rigidbody.EulerAngles();
            quaternion = aces.rigidbody.UnitQuaternion();
            test.verifyEqual(euler.convertTo(quaternion, zeros(3,1)), [1; 0; 0; 0])
            for yaw = [pi/2, pi - 1e-10, pi + 1e-10]
                Theta = [0; 0; yaw];
                q_IB = euler.convertTo(quaternion, Theta);
                test.verifyGreaterThanOrEqual(q_IB(1), 0)
                test.verifyEqual(norm(q_IB), 1, 'AbsTol', 1e-14)
                R_IB = euler.toRotationMatrix(Theta);
                Theta = quaternion.convertTo(euler, -q_IB);
                test.verifyEqual(euler.toRotationMatrix(Theta), R_IB, 'AbsTol', 1e-14)
            end

            % Exact half-turn with two equally large axis components.
            R_IB = single([0 -1 0; -1 0 0; 0 0 -1]);
            q_IB = quaternion.fromRotationMatrix(R_IB);
            test.verifyClass(q_IB, 'single')
            test.verifyEqual(q_IB, single([0; 1; -1; 0]/sqrt(2)), 'AbsTol', 2*eps('single'))
            test.verifyEqual(quaternion.toRotationMatrix(q_IB), R_IB, 'AbsTol', 4*eps('single'))
        end

        function rotationMatrixKinematics(test)
            matrix = aces.rigidbody.RotationMatrix();
            R_IB = single([0 -1 0; 1 0 0; 0 0 1]);
            coordinates = matrix.fromRotationMatrix(R_IB);
            test.verifyEqual(coordinates, single([0; 1; 0; -1; 0; 0; 0; 0; 1]))
            test.verifyEqual(matrix.toRotationMatrix(coordinates), R_IB)

            omega = single([2; -1; 3]);
            R_IB_dot = reshape(matrix.kinematics(coordinates, omega), 3, 3);
            test.verifyEqual(R_IB_dot, R_IB * aces.so3.hat(omega))
            test.verifyEqual(R_IB.'*R_IB_dot + R_IB_dot.'*R_IB, zeros(3,'single'))
        end

        function rotationMatrixConversions(test)
            matrix = aces.rigidbody.RotationMatrix();
            euler = aces.rigidbody.EulerAngles();
            quat = aces.rigidbody.UnitQuaternion();
            for pitch = [0.2, pi/2]
                Theta = [0.3; pitch; -0.5];
                coordinates = euler.convertTo(matrix, Theta);
                R_IB = euler.toRotationMatrix(Theta);
                test.verifyEqual(coordinates, R_IB(:))
                Theta = matrix.convertTo(euler, coordinates);
                test.verifyEqual(euler.toRotationMatrix(Theta), R_IB, 'AbsTol', 1e-14)
                q_IB = matrix.convertTo(quat, coordinates);
                test.verifyEqual(quat.convertTo(matrix, q_IB), coordinates, 'AbsTol', 1e-14)
            end
        end

        function stateIndicesAndDynamics(test)
            I = diag([2 3 4]);
            eulerBody = aces.rigidbody.RigidBody(2, I);
            Theta = [0.3; -0.4; 0.5];
            s = [1; 2; -3];
            nu = [10; 1; -2; 0.1; 0.2; 0.3];
            F = [2; 4; 6];
            M = [1; 2; 3];
            g = [0; 0; 9.81];
            reference = eulerBody.dynamics([s; Theta; nu], F, M, g);
            attitudes = {eulerBody.Attitude, aces.rigidbody.UnitQuaternion(), ...
                aces.rigidbody.RotationMatrix(), aces.rigidbody.RotationVectorAttitude()};
            counts = [12 13 18 12];
            for k = 1:numel(attitudes)
                body = aces.rigidbody.RigidBody(2, I, Attitude=attitudes{k});
                model = aces.AircraftModel(RigidBody=body, Estimator=struct('NumStates', 1));
                n_rb = counts(k);
                test.verifyEqual(model.Layout.RigidBody, 1:n_rb)
                test.verifyEqual(model.Layout.Estimator, n_rb+1)
                idx = body.Layout;
                test.verifyEqual(model.Layout.RigidBody(idx.Attitude), 4:n_rb-6)
                coordinates = eulerBody.Attitude.convertTo(body.Attitude, Theta);
                x_rb = [s; coordinates; nu];
                test.verifyEqual(x_rb(idx.Position), s)
                test.verifyEqual(x_rb(idx.Velocity), nu(1:3))
                test.verifyEqual(x_rb(idx.AngularVelocity), nu(4:6))

                f_rb = body.dynamics(x_rb, F, M, g);
                physical = [idx.Position idx.Velocity idx.AngularVelocity];
                test.verifyEqual(f_rb(physical), reference([1:3 7:12]), 'AbsTol', 1e-13)
                J_eta = body.kinematicsMatrix([s; coordinates]);
                test.verifyEqual(f_rb(1:n_rb-6), J_eta*nu, 'AbsTol', 1e-14)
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
            x_rb = states.RigidBody;
            test.verifyEqual(x_rb(body.Layout.Position), [1; 2; -3])
            w_gen = wind.output(states.Wind, x_rb, 0);
            [v_r, omega_r] = aces.wind.windTriangle(x_rb, w_gen, Attitude=model.RigidBody.Attitude);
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
            f_rb = body.dynamics([eta; nu], F, M, g);
            test.verifyEqual(f_rb(1:6), [2; -3; -1; 1; 1; 2], 'AbsTol', 1e-14)
            % The transport term is [-5; 5; 5] and the gyroscopic moment is [2; -2; -2].
            test.verifyEqual(f_rb(7:12), [-4; 17; 8; 1.5; 0; 0.25], 'AbsTol', 1e-14)
            test.verifyEqual(body.massMatrix(), diag([2 2 2 2 3 4]))
        end

        function freeMotionConservesMomentum(test)
            I = [3 0 -1; 0 4 0; -1 0 5];
            body = aces.rigidbody.RigidBody(2, I);
            test.verifyEqual(body.I, I)
            Theta = [0.4; -0.5; 0.3];
            v = [3; -1; 2];
            omega = [0.7; 0.2; -0.5];
            eta = [zeros(3,1); Theta];
            z = zeros(3,1);
            f_rb = body.dynamics([eta; v; omega], z, z, z);
            J_eta = body.kinematicsMatrix(eta);
            test.verifyEqual(f_rb(1:6), J_eta * [v; omega], 'AbsTol', 1e-14)

            % Differentiate the rotation along the computed attitude rates.
            R_IB = body.Attitude.toRotationMatrix(Theta);
            h = 1e-5;
            step = h * f_rb(4:6);
            R_IB_dot = (body.Attitude.toRotationMatrix(Theta + step) - ...
                    body.Attitude.toRotationMatrix(Theta - step)) / (2*h);
            test.verifyEqual(R_IB_dot, R_IB * aces.so3.hat(omega), 'AbsTol', 1e-10)
            test.verifyEqual(R_IB_dot*v + R_IB*f_rb(7:9), z, 'AbsTol', 1e-9)
            test.verifyEqual(R_IB_dot*I*omega + R_IB*I*f_rb(10:12), z, 'AbsTol', 1e-9)
        end

        function rotationsAndPrincipalAngles(test)
            attitude = aces.rigidbody.EulerAngles();
            for pitch = [-0.3, 2.1, pi/2 - 1e-7, -pi/2 + 1e-7]
                R_IB = attitude.toRotationMatrix([0.7; pitch; -0.8]);
                test.verifyEqual(R_IB.'*R_IB, eye(3), 'AbsTol', 1e-14)
                test.verifyEqual(det(R_IB), 1, 'AbsTol', 1e-14)
                Theta = attitude.fromRotationMatrix(R_IB);
                test.verifyLessThanOrEqual(abs(Theta(2)), pi/2)
                test.verifyEqual(attitude.toRotationMatrix(Theta), R_IB, 'AbsTol', 1e-14)
            end
        end

        function gimbalLock(test)
            body = aces.rigidbody.RigidBody(1, eye(3));
            quaternion = aces.rigidbody.UnitQuaternion();
            z = zeros(3,1);
            for pitch = [-pi/2, pi/2]
                x_rb = [z; 0.7; pitch; -0.8; z; z];
                state = body.stateView(x_rb);
                q_IB = body.Attitude.convertTo(quaternion, x_rb(4:6));
                Theta = quaternion.convertTo(body.Attitude, q_IB);
                test.verifyEqual(Theta(3), 0)
                test.verifyEqual(body.Attitude.toRotationMatrix(Theta), state.R_IB, 'AbsTol', 1e-14)
                test.verifyEqual(norm(quaternion.kinematics(q_IB, [0; 1; 0])), 0.5, 'AbsTol', 1e-14)
                test.verifyError(@() body.kinematicsMatrix(x_rb(1:6)), 'aces:SingularEulerRates')
                test.verifyError(@() body.dynamics(x_rb, z, z, z), 'aces:SingularEulerRates')
            end
        end

        function rotationValidationAtConversion(test)
            matrix = aces.rigidbody.RotationMatrix();
            targets = {aces.rigidbody.EulerAngles(), aces.rigidbody.UnitQuaternion(), ...
                matrix, aces.rigidbody.RotationVectorAttitude()};
            for k = 1:numel(targets)
                target = targets{k};
                test.verifyError(@() target.fromRotationMatrix(diag([1 1 -1])), ...
                    'aces:InvalidRotation')
            end

            % Intermediate solver states may drift off SO(3).
            R_IB = diag([1 1 1+1e-6]);
            test.verifyEqual(matrix.toRotationMatrix(R_IB(:)), R_IB)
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
