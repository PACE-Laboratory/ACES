classdef OrnsteinUhlenbeckMeasurement < aces.measurement.MeasurementModel
    % Add a colored error state to a nominal measurement column.
    % tau is the positive correlation time in seconds. The noise intensity
    % factor sqrt_R has one row per measurement and one column per Wiener
    % input. nominal(x_meas, x, t) returns the readings before adding error.

    properties (SetAccess=immutable)
        tau
        sqrt_R
    end

    properties (Access=private)
        Nominal
    end

    methods
        function obj = OrnsteinUhlenbeckMeasurement(tau, sqrt_R, nominal)
            arguments
                tau
                sqrt_R
                nominal (1,1) function_handle
            end
            name = 'aces.measurement.OrnsteinUhlenbeckMeasurement';
            types = {'single','double'};
            validateattributes(tau, types, {'real','finite','scalar','positive'}, name, 'tau')
            validateattributes(sqrt_R, types, {'real','finite','2d'}, name, 'sqrt_R')
            [n_meas, m_meas] = size(sqrt_R);
            mustBePositive(n_meas)
            obj@aces.measurement.MeasurementModel(n_meas, m_meas, n_meas);
            obj.tau = tau;
            obj.sqrt_R = sqrt_R;
            obj.Nominal = nominal;
        end

        function f_meas = drift(obj, x_meas, x, t)
            obj.checkInputs(x_meas, x, t)
            f_meas = -x_meas / obj.tau;
        end

        function sigma_meas = diffusion(obj, x_meas, x, t)
            obj.checkInputs(x_meas, x, t)
            sigma_meas = obj.sqrt_R / obj.tau;
        end

        function y_meas = output(obj, x_meas, x, t)
            obj.checkInputs(x_meas, x, t)
            reading = obj.Nominal(x_meas, x, t);
            obj.checkOutput(reading)
            y_meas = reading + x_meas;
        end
    end
end
