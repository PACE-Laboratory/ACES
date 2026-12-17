classdef ConstantWind < aces.wind.WindModel
    % Spatially uniform, stationary wind.
    % `ConstantWind(w, omega_w)` takes inertial velocity and body-frame
    % apparent angular velocity. Each omitted vector defaults to zero.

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

        function f_w = drift(~, x_w, ~, ~)
            % Return the empty state column.
            f_w = x_w;
        end

        function sigma_w = diffusion(~, ~, ~, ~)
            % There are no states or noise inputs.
            sigma_w = zeros(0,0);
        end

        function w_gen = output(obj, ~, ~, ~)
            % Return the constant generalized wind velocity.
            w_gen = [obj.w; obj.omega_w];
        end
    end
end
