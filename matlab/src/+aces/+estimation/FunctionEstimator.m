classdef FunctionEstimator < aces.estimation.EstimatorModel
    % Define an estimator with two function handles.
    % FunctionEstimator(numStates, numMeasurements, numOutputs, f_est, h_est)
    % calls both handles with (x_est, y_meas, t). Capture fixed parameters
    % in the handles. Return a numStates-by-1 derivative from f_est and a
    % numOutputs-by-1 feedback vector xhat from h_est.

    properties (Access=private)
        f_est
        h_est
    end

    methods
        function obj = FunctionEstimator(numStates, numMeasurements, numOutputs, f_est, h_est)
            arguments
                numStates
                numMeasurements
                numOutputs
                f_est (1,1) function_handle
                h_est (1,1) function_handle
            end
            obj@aces.estimation.EstimatorModel(numStates, numMeasurements, numOutputs);
            obj.f_est = f_est;
            obj.h_est = h_est;
        end

        function f_est = dynamics(obj, x_est, y_meas, t)
            obj.checkInputs(x_est, y_meas, t)
            f_est = obj.f_est(x_est, y_meas, t);
            validateattributes(f_est, {'single','double'}, {'real','finite','size',[obj.NumStates 1]}, ...
                'aces.estimation.FunctionEstimator', 'f_est')
        end

        function xhat = output(obj, x_est, y_meas, t)
            obj.checkInputs(x_est, y_meas, t)
            xhat = obj.h_est(x_est, y_meas, t);
            validateattributes(xhat, {'single','double'}, {'real','finite','size',[obj.NumOutputs 1]}, ...
                'aces.estimation.FunctionEstimator', 'xhat')
        end
    end
end
