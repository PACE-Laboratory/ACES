classdef UniformGravity
    % Uniform downward NED acceleration with magnitude g (m/s^2).

    properties (SetAccess=immutable)
        g
    end

    methods
        function obj = UniformGravity(g)
            arguments
                g (1,1) {mustBeFloat,mustBeReal,mustBeFinite,mustBeNonnegative} = 9.81
            end
            obj.g = g;
        end

        function g = gravity(obj, s)
            % Return the NED acceleration at position s (m).
            validateattributes(s, {'single','double'}, {'real','finite','size',[3 1]}, ...
                'aces.environment.UniformGravity', 's')
            g = [0; 0; obj.g];
        end
    end
end
