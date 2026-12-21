classdef NASAMetricAtmosphere
    % NASA Glenn metric atmosphere. Each higher layer starts at its
    % lower boundary. The troposphere fit extends below sea level.

    methods
        function rho = density(~, h)
            % Density (kg/m^3) at MSL altitude h (m), with T in deg C and p in kPa.
            arguments
                ~
                h (1,1) {mustBeFloat,mustBeReal,mustBeFinite}
            end
            if h < 11000
                T = 15.04 - 0.00649*h;
                p = 101.29 * ((T + 273.1) / 288.08)^5.256;
            elseif h < 25000
                T = -56.46;
                p = 22.65 * exp(1.73 - 0.000157*h);
            else
                T = -131.21 + 0.00299*h;
                p = 2.488 * ((T + 273.1) / 216.6)^(-11.388);
            end
            rho = p / (0.2869 * (T + 273.1));
            mustBeFinite(rho)
        end
    end
end
