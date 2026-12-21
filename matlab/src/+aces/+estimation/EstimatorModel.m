classdef (Abstract) EstimatorModel
    % Continuous-time estimator with external state x_est.
    % Both maps take (x_est, y_meas, t). All aircraft and environment
    % information enters through y_meas, including known inputs.
    % Use finite real single or double columns and nonnegative scalar
    % time t in seconds. x_est and f_est have NumStates rows (zero for
    % static maps), y_meas has NumMeasurements rows and xhat has NumOutputs.

    properties (SetAccess=immutable)
        NumStates
        NumMeasurements
        NumOutputs
    end

    methods (Abstract)
        f_est = dynamics(obj, x_est, y_meas, t)
        xhat = output(obj, x_est, y_meas, t)
    end

    methods (Access=protected)
        function obj = EstimatorModel(numStates, numMeasurements, numOutputs)
            name = 'aces.estimation.EstimatorModel';
            counts = {'scalar','real','finite','integer','nonnegative'};
            validateattributes(numStates, {'numeric'}, counts, name, 'numStates')
            validateattributes(numMeasurements, {'numeric'}, counts, name, 'numMeasurements')
            validateattributes(numOutputs, {'numeric'}, counts, name, 'numOutputs')
            obj.NumStates = double(numStates);
            obj.NumMeasurements = double(numMeasurements);
            obj.NumOutputs = double(numOutputs);
        end

        function checkInputs(obj, x_est, y_meas, t)
            name = 'aces.estimation.EstimatorModel';
            types = {'single','double'};
            validateattributes(x_est, types, {'real','finite','size',[obj.NumStates 1]}, name, 'x_est')
            validateattributes(y_meas, types, {'real','finite','size',[obj.NumMeasurements 1]}, name, 'y_meas')
            validateattributes(t, types, {'scalar','real','finite','nonnegative'}, name, 't')
        end
    end
end
