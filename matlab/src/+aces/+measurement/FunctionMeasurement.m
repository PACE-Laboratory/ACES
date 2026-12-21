classdef FunctionMeasurement < aces.measurement.MeasurementModel
    % Define drift, diffusion and measured output with function handles.
    % All handles take (x_meas, x, t). Return numStates-by-1 drift,
    % numStates-by-numNoiseInputs diffusion and numOutputs-by-1 output.
    % Capture fixed parameters in the handles.

    properties (Access=private)
        f_meas
        sigma_meas
        h_meas
    end

    methods
        function obj = FunctionMeasurement(numStates, numNoiseInputs, numOutputs, f_meas, sigma_meas, h_meas)
            arguments
                numStates
                numNoiseInputs
                numOutputs
                f_meas (1,1) function_handle
                sigma_meas (1,1) function_handle
                h_meas (1,1) function_handle
            end
            obj@aces.measurement.MeasurementModel(numStates, numNoiseInputs, numOutputs);
            obj.f_meas = f_meas;
            obj.sigma_meas = sigma_meas;
            obj.h_meas = h_meas;
        end

        function f_meas = drift(obj, x_meas, x, t)
            obj.checkInputs(x_meas, x, t)
            f_meas = obj.f_meas(x_meas, x, t);
            validateattributes(f_meas, {'single','double'}, {'real','finite','size',[obj.NumStates 1]}, ...
                'aces.measurement.FunctionMeasurement', 'f_meas')
        end

        function sigma_meas = diffusion(obj, x_meas, x, t)
            obj.checkInputs(x_meas, x, t)
            sigma_meas = obj.sigma_meas(x_meas, x, t);
            validateattributes(sigma_meas, {'single','double'}, ...
                {'real','finite','size',[obj.NumStates obj.NumNoiseInputs]}, ...
                'aces.measurement.FunctionMeasurement', 'sigma_meas')
        end

        function y_meas = output(obj, x_meas, x, t)
            obj.checkInputs(x_meas, x, t)
            y_meas = obj.h_meas(x_meas, x, t);
            obj.checkOutput(y_meas)
        end
    end
end
