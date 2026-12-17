classdef RigidBody
    % Rigid aircraft with an external state column [s; coordinates; v; omega].
    % RigidBody(m, MoI) takes mass and body-frame inertia about the CG.
    % Attitude selects EulerAngles (default), UnitQuaternion or RotationMatrix.
    % Layout gives the local Position, Attitude, Velocity and AngularVelocity indices.

    properties (SetAccess=immutable)
        m
        MoI
        Attitude
        Layout
        NumStates
    end

    methods
        function obj = RigidBody(m, MoI, options)
            arguments
                m
                MoI
                options.Attitude (1,1) aces.rigidbody.AttitudeRepresentation = aces.rigidbody.EulerAngles()
            end
            name = 'aces.rigidbody.RigidBody';
            types = {'single','double'};
            validateattributes(m, types, {'real','finite','scalar','positive'}, name, 'm')
            validateattributes(MoI, types, {'real','finite','size',[3 3]}, name, 'MoI')
            [~, flag] = chol(MoI);
            if ~issymmetric(MoI) || flag ~= 0
                error('aces:InvalidInertia', 'MoI must be symmetric positive definite.')
            end
            obj.m = m;
            obj.MoI = MoI;
            obj.Attitude = options.Attitude;

            n_pose = 3 + obj.Attitude.NumCoordinates;
            layout.Position = 1:3;
            layout.Attitude = 4:n_pose;
            layout.Velocity = n_pose + (1:3);
            layout.AngularVelocity = n_pose + (4:6);
            obj.Layout = layout;
            obj.NumStates = n_pose + 6;
        end

        function state = stateView(obj, x_rb)
            % Decode the state for models that consume position, rotation and body velocities.
            validateattributes(x_rb, {'single','double'}, {'real','size',[obj.NumStates 1]}, ...
                'aces.rigidbody.RigidBody.stateView', 'x_rb')
            layout = obj.Layout;
            state.s = x_rb(layout.Position);
            state.R_IB = obj.Attitude.toRotationMatrix(x_rb(layout.Attitude));
            state.v = x_rb(layout.Velocity);
            state.omega = x_rb(layout.AngularVelocity);
        end

        function J_eta = kinematicsMatrix(obj, eta)
            % Map [v; omega] to the time derivative of the pose [s; coordinates].
            n_pose = obj.Layout.Attitude(end);
            validateattributes(eta, {'single','double'}, {'real','size',[n_pose 1]}, ...
                'aces.rigidbody.RigidBody.kinematicsMatrix', 'eta')
            coordinates = eta(obj.Layout.Attitude);
            J_eta = blkdiag(obj.Attitude.toRotationMatrix(coordinates), ...
                            obj.Attitude.rateMatrix(coordinates));
        end

        function mass_matrix = massMatrix(obj)
            % Return the 6-by-6 generalized mass matrix in [v; omega] order.
            mass_matrix = blkdiag(obj.m * eye(3,'like',obj.MoI), obj.MoI);
        end

        function xdot = dynamics(obj, x_rb, F, M, g)
            % Return the state derivatives for body-frame force and moment
            % at the CG and inertial gravitational acceleration.
            name = 'aces.rigidbody.RigidBody.dynamics';
            types = {'single','double'};
            attrs = {'real','size',[3 1]};
            validateattributes(F, types, attrs, name, 'F')
            validateattributes(M, types, attrs, name, 'M')
            validateattributes(g, types, attrs, name, 'g')

            state = obj.stateView(x_rb);
            v = state.v;
            omega = state.omega;
            s_dot = state.R_IB * v;
            rates = obj.Attitude.kinematics(x_rb(obj.Layout.Attitude), omega);
            v_dot = cross(v, omega) + state.R_IB.' * g + F / obj.m;
            omega_dot = obj.MoI \ (cross(obj.MoI * omega, omega) + M);
            xdot = [s_dot; rates; v_dot; omega_dot];
        end
    end
end
