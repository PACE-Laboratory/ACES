function obj = estimatorModel(spec, varargin)
% Construct a scalar aces.estimation.EstimatorModel.
%   aces.estimatorModel("Identity", numMeasurements) passes y_meas through.
%   aces.estimatorModel(numStates, numMeasurements, numOutputs, f_est, h_est)
%   calls both handles with (x_est, y_meas, t).
%   For a custom subclass, pass its constructor handle and arguments.

if isnumeric(spec)
    obj = aces.estimation.FunctionEstimator(spec, varargin{:});
elseif isa(spec, 'function_handle')
    obj = spec(varargin{:});
    if ~isa(obj, 'aces.estimation.EstimatorModel') || ~isscalar(obj)
        error('aces:InvalidSubsystem', ...
            'The constructor must return a scalar aces.estimation.EstimatorModel.')
    end
else
    mustBeTextScalar(spec)
    switch spec
        case {"Identity", "IdentityEstimator"}
            obj = aces.estimation.IdentityEstimator(varargin{:});
        otherwise
            error('aces:UnknownModel', 'Unknown built-in estimator model "%s".', spec)
    end
end
end
