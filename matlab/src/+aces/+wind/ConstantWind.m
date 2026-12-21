classdef ConstantWind < aces.wind.WindModel
    % Spatially uniform, stationary wind with no states or noise inputs.
    % `ConstantWind(w, omega_w)` takes NED wind w (m/s) and apparent
    % body-axis angular wind omega_w (rad/s). Both are finite real single
    % or double three-vectors. Rows are stored as columns. Omitted vectors
    % default to zero, so ConstantWind() gives calm air.

    properties (SetAccess=immutable)
        w
        omega_w
    end

    methods
        function obj = ConstantWind(w, omega_w)
            arguments
                w = zeros(3,1)
                omega_w = zeros(3,1)
            end
            obj@aces.wind.WindModel(0, 0);
            attrs = {'vector','numel',3,'real','finite'};
            validateattributes(w, {'single','double'}, attrs, 'aces.wind.ConstantWind', 'w')
            validateattributes(omega_w, {'single','double'}, attrs, 'aces.wind.ConstantWind', 'omega_w')
            obj.w = w(:);
            obj.omega_w = omega_w(:);
        end

        function f_w = drift(~, x_w, x_rb, ~)
            % Return the empty state column.
            checkRigidBodyState(x_rb)
            f_w = zeros(0,1,'like',x_w);
        end

        function sigma_w = diffusion(~, ~, x_rb, ~)
            % There are no states or noise inputs.
            checkRigidBodyState(x_rb)
            sigma_w = zeros(0,0);
        end

        function w_gen = output(obj, ~, x_rb, ~)
            % Return the constant generalized wind velocity.
            checkRigidBodyState(x_rb)
            w_gen = [obj.w; obj.omega_w];
        end
    end
end
