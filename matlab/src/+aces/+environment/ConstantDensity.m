classdef ConstantDensity
    % Constant atmospheric density rho (kg/m^3).

    properties (SetAccess=immutable)
        rho
    end

    methods
        function obj = ConstantDensity(rho)
            arguments
                rho (1,1) {mustBeFloat,mustBeReal,mustBeFinite,mustBeNonnegative} = 1.225
            end
            obj.rho = rho;
        end

        function rho = density(obj, h)
            % Return the density at MSL altitude h (m).
            validateattributes(h, {'single','double'}, {'real','finite','scalar'}, ...
                'aces.environment.ConstantDensity', 'h')
            rho = obj.rho;
        end
    end
end
