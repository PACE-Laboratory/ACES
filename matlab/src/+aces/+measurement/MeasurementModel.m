classdef (Abstract) MeasurementModel
    % Measurement maps with external state and Wiener inputs.
    % All three maps take (x_meas, x, t). x_meas is the NumStates-row
    % measurement block of the complete simulation column x. Time t is
    % nonnegative in seconds. Use finite real single or double values.
    % The solver supplies the Wiener increments outside these maps.

    properties (SetAccess=immutable)
        NumStates
        NumNoiseInputs
        NumOutputs
    end

    methods (Abstract)
        f_meas = drift(obj, x_meas, x, t)
        sigma_meas = diffusion(obj, x_meas, x, t)
        y_meas = output(obj, x_meas, x, t)
    end

    methods (Access=protected)
        function obj = MeasurementModel(numStates, numNoiseInputs, numOutputs)
            name = 'aces.measurement.MeasurementModel';
            counts = {'scalar','real','finite','integer','nonnegative'};
            validateattributes(numStates, {'numeric'}, counts, name, 'numStates')
            validateattributes(numNoiseInputs, {'numeric'}, counts, name, 'numNoiseInputs')
            validateattributes(numOutputs, {'numeric'}, counts, name, 'numOutputs')
            obj.NumStates = double(numStates);
            obj.NumNoiseInputs = double(numNoiseInputs);
            obj.NumOutputs = double(numOutputs);
        end

        function checkInputs(obj, x_meas, x, t)
            name = 'aces.measurement.MeasurementModel';
            types = {'single','double'};
            validateattributes(x_meas, types, {'real','finite','size',[obj.NumStates 1]}, name, 'x_meas')
            validateattributes(x, types, {'real','finite','column'}, name, 'x')
            validateattributes(t, types, {'real','finite','scalar','nonnegative'}, name, 't')
        end

        function checkOutput(obj, y_meas)
            validateattributes(y_meas, {'single','double'}, {'real','finite','size',[obj.NumOutputs 1]}, ...
                'aces.measurement.MeasurementModel', 'y_meas')
        end
    end
end
