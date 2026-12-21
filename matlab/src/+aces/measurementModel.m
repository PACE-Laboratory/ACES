function obj = measurementModel(spec, varargin)
% Construct a scalar aces.measurement.MeasurementModel.
%   "RigidBody", body selects the rigid-body state in its native coordinates.
%   "Ideal", n_x, exogenous appends [w_gen; y_res] to the full state.
%   "Stateless", numOutputs, h_meas selects any deterministic output.
%   "OrnsteinUhlenbeck", tau, sqrt_R, nominal adds colored measurement error.
%   For general maps pass numStates, numNoiseInputs, numOutputs, f_meas,
%   sigma_meas and h_meas. All callbacks receive (x_meas, x, t).
%   For a custom subclass, pass its constructor handle and arguments.

if isnumeric(spec)
    obj = aces.measurement.FunctionMeasurement(spec, varargin{:});
elseif isa(spec, 'function_handle')
    obj = spec(varargin{:});
    if ~isa(obj, 'aces.measurement.MeasurementModel') || ~isscalar(obj)
        error('aces:InvalidSubsystem', ...
            'The constructor must return a scalar aces.measurement.MeasurementModel.')
    end
else
    mustBeTextScalar(spec)
    switch spec
        case "RigidBody"
            obj = rigidBodyMeasurement(varargin{:});
        case "Ideal"
            obj = idealMeasurement(varargin{:});
        case "Stateless"
            obj = stateless(varargin{:});
        case {"OrnsteinUhlenbeck", "OrnsteinUhlenbeckMeasurement"}
            obj = aces.measurement.OrnsteinUhlenbeckMeasurement(varargin{:});
        otherwise
            error('aces:UnknownModel', 'Unknown built-in measurement model "%s".', spec)
    end
end
end

function obj = stateless(numOutputs, h_meas)
obj = aces.measurement.FunctionMeasurement(0, 0, numOutputs, ...
    @(x_meas, ~, ~) x_meas, @(x_meas, ~, ~) zeros(0,0,'like',x_meas), h_meas);
end

function obj = rigidBodyMeasurement(body)
% The rigid body is the first block in the extended simulation state.
n_rb = body.NumStates;
obj = stateless(n_rb, @(~, x, ~) x(1:n_rb, :));
end

function obj = idealMeasurement(n_x, exogenous)
arguments
    n_x (1,1) {mustBeNumeric,mustBeReal,mustBeFinite,mustBeInteger,mustBeNonnegative}
    exogenous (1,1) function_handle
end
n_x = double(n_x);
obj = stateless(n_x + 12, @output);

    function y_meas = output(x_meas, x, t)
        validateattributes(x, {'single','double'}, {'size',[n_x 1]}, 'aces.measurementModel', 'x')
        y_exo = exogenous(x_meas, x, t);
        validateattributes(y_exo, {'single','double'}, {'real','finite','size',[12 1]}, ...
            'aces.measurementModel', 'y_exo')
        y_meas = [x; y_exo];
    end
end
