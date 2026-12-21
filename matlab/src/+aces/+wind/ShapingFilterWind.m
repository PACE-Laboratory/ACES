classdef ShapingFilterWind < aces.wind.WindModel
    % Continuous-time turbulence filter driven by six independent Wiener inputs.
    % `ShapingFilterWind(A_w, B_w, C_delta_w_b, C_omega_w, w_bar)` takes finite
    % real single or double arrays. A_w is the n_w-by-n_w drift matrix and B_w
    % is the n_w-by-6 diffusion matrix for an n_w-by-1 state x_w.
    % The two 3-by-n_w output matrices map x_w to body-axis velocity fluctuations
    % (m/s) and apparent body-axis angular velocity (rad/s), respectively.
    % Optional w_bar is a three-element row or column of NED bulk wind (m/s),
    % stored as a column and zero by default.
    % Set Attitude=body.Attitude to interpret x_rb in the body's coordinates.
    % The default is aces.rigidbody.EulerAngles().

    properties (SetAccess=immutable)
        Attitude
        A_w
        B_w
        C_delta_w_b
        C_omega_w
        w_bar
    end

    methods
        function obj = ShapingFilterWind(A_w, B_w, C_delta_w_b, C_omega_w, w_bar, options)
            arguments
                A_w
                B_w
                C_delta_w_b
                C_omega_w
                w_bar = zeros(3,1)
                options.Attitude (1,1) aces.rigidbody.AttitudeRepresentation = aces.rigidbody.EulerAngles()
            end
            name = 'aces.wind.ShapingFilterWind';
            types = {'single','double'};
            n_w = size(A_w, 1);
            validateattributes(A_w, types, {'real','finite','square'}, name, 'A_w')
            validateattributes(B_w, types, {'real','finite','size',[n_w 6]}, name, 'B_w')
            validateattributes(C_delta_w_b, types, {'real','finite','size',[3 n_w]}, name, 'C_delta_w_b')
            validateattributes(C_omega_w, types, {'real','finite','size',[3 n_w]}, name, 'C_omega_w')
            validateattributes(w_bar, types, {'real','finite','vector','numel',3}, name, 'w_bar')
            obj@aces.wind.WindModel(n_w, 6);
            obj.Attitude = options.Attitude;
            obj.A_w = A_w;
            obj.B_w = B_w;
            obj.C_delta_w_b = C_delta_w_b;
            obj.C_omega_w = C_omega_w;
            obj.w_bar = w_bar(:);
        end

        function f_w = drift(obj, x_w, x_rb, ~)
            % Evaluate the linear state drift.
            checkRigidBodyState(x_rb)
            validateattributes(x_w, {'single','double'}, {'real','finite','size',[obj.NumStates 1]}, ...
                'aces.wind.ShapingFilterWind', 'x_w')
            f_w = obj.A_w*x_w;
        end

        function sigma_w = diffusion(obj, ~, x_rb, ~)
            % Return the noise input matrix without drawing samples.
            checkRigidBodyState(x_rb)
            sigma_w = obj.B_w;
        end

        function w_gen = output(obj, x_w, x_rb, ~)
            % Rotate the translational fluctuation into the bulk wind's frame.
            validateattributes(x_w, {'single','double'}, {'real','finite','size',[obj.NumStates 1]}, ...
                'aces.wind.ShapingFilterWind', 'x_w')
            R_IB = obj.Attitude.rotationMatrix(x_rb);
            delta_w_b = obj.C_delta_w_b*x_w;
            omega_w = obj.C_omega_w*x_w;
            w_gen = [obj.w_bar + R_IB*delta_w_b; omega_w];
        end
    end
end
