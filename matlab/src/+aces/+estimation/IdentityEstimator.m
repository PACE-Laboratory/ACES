classdef IdentityEstimator < aces.estimation.EstimatorModel
    % Pass the entire measurement column through to the controller.
    % IdentityEstimator(numMeasurements) has no state. Use zeros(0,1)
    % for x_est. The output preserves measurement order, units and errors.

    methods
        function obj = IdentityEstimator(numMeasurements)
            obj@aces.estimation.EstimatorModel(0, numMeasurements, numMeasurements);
        end

        function f_est = dynamics(obj, x_est, y_meas, t)
            obj.checkInputs(x_est, y_meas, t)
            f_est = x_est;
        end

        function xhat = output(obj, x_est, y_meas, t)
            obj.checkInputs(x_est, y_meas, t)
            xhat = y_meas;
        end
    end
end
