classdef (Abstract) EnvironmentModel
    % Stateless gravity and density fields at a 3-by-1 NED position s (m).
    % Return a 3-by-1 NED acceleration g (m/s^2) and a nonnegative scalar
    % density rho (kg/m^3). Use finite real single or double values.

    methods (Abstract)
        g = gravity(obj, s)
        rho = density(obj, s)
    end

    methods
        function [g, rho] = output(obj, s)
            % Evaluate both fields at the same inertial position.
            g = obj.gravity(s);
            rho = obj.density(s);
        end
    end
end
