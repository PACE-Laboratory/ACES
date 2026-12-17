classdef ShapingFilterWind < aces.wind.WindModel
    % Continuous-time turbulence filter driven by six independent Wiener inputs.
    % `ShapingFilterWind(A_w, B_w, C_delta_w_b, C_omega_w, w_bar)` infers
    % the state count from A_w. The inertial bulk wind w_bar defaults to zero.

    properties (SetAccess=immutable)
        A_w
        B_w
        C_delta_w_b
        C_omega_w
        w_bar
    end

    methods
        function obj = ShapingFilterWind(A_w, B_w, C_delta_w_b, C_omega_w, w_bar)
            arguments
                A_w
                B_w
                C_delta_w_b
                C_omega_w
                w_bar = zeros(3,1)
            end
            name = 'aces.wind.ShapingFilterWind';
            types = {'single','double'};
            n = size(A_w, 1);
            validateattributes(A_w, types, {'real','finite','square'}, name, 'A_w')
            validateattributes(B_w, types, {'real','finite','size',[n 6]}, name, 'B_w')
            validateattributes(C_delta_w_b, types, {'real','finite','size',[3 n]}, name, 'C_delta_w_b')
            validateattributes(C_omega_w, types, {'real','finite','size',[3 n]}, name, 'C_omega_w')
            validateattributes(w_bar, types, {'real','finite','vector','numel',3}, name, 'w_bar')
            obj@aces.wind.WindModel(n, 6);
            obj.A_w = A_w;
            obj.B_w = B_w;
            obj.C_delta_w_b = C_delta_w_b;
            obj.C_omega_w = C_omega_w;
            obj.w_bar = w_bar(:);
        end

        function f_w = drift(obj, x_w, ~, ~)
            % Evaluate the linear state drift.
            f_w = obj.A_w*x_w;
        end

        function sigma_w = diffusion(obj, ~, ~, ~)
            % Return the noise input matrix without drawing samples.
            sigma_w = obj.B_w;
        end

        function w_gen = output(obj, x_w, x_rb, ~)
            % Rotate the translational fluctuation into the bulk wind's frame.
            delta_w_b = obj.C_delta_w_b*x_w;
            omega_w = obj.C_omega_w*x_w;
            w_gen = [obj.w_bar + x_rb.R_IB*delta_w_b; omega_w];
        end
    end
end
