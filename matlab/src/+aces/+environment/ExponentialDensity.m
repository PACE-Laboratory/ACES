classdef ExponentialDensity
    % Exponential atmosphere with density rho0 (kg/m^3) at reference MSL
    % altitude h0 (m) and positive scale height h_scale (m). This h0 is
    % independent of the NED origin altitude set on Environment.

    properties (SetAccess=immutable)
        rho0
        h0
        h_scale
    end

    methods
        function obj = ExponentialDensity(rho0, h0, h_scale)
            arguments
                rho0 (1,1) {mustBeFloat,mustBeReal,mustBeFinite,mustBeNonnegative}
                h0 (1,1) {mustBeFloat,mustBeReal,mustBeFinite}
                h_scale (1,1) {mustBeFloat,mustBeReal,mustBeFinite,mustBePositive}
            end
            obj.rho0 = rho0;
            obj.h0 = h0;
            obj.h_scale = h_scale;
        end

        function rho = density(obj, h)
            % Return the density at MSL altitude h (m).
            arguments
                obj
                h (1,1) {mustBeFloat,mustBeReal,mustBeFinite}
            end
            if obj.rho0 == 0
                rho = obj.rho0;
            else
                rho = obj.rho0 * exp(-(h - obj.h0) / obj.h_scale);
                mustBeFinite(rho)
            end
        end
    end
end
