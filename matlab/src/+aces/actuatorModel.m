function obj = actuatorModel(spec, varargin)
% Construct a scalar aces.actuator.ActuatorModel.
%   Use aces.actuatorModel("Direct", numChannels) for immediate response or
%   aces.actuatorModel("FirstOrder", tau) for one lag per channel. The full
%   names DirectActuator and FirstOrderActuator also work.
%
%   aces.actuatorModel(numStates, numChannels, f_act, h_act, parameters)
%   calls both handles with (x_act, v_r, omega_r, u, parameters). Omitted
%   parameters default to [].
%
%   For a custom subclass, pass its constructor handle and arguments.

if isnumeric(spec)
    obj = aces.actuator.FunctionActuator(spec, varargin{:});
elseif isa(spec, 'function_handle')
    obj = spec(varargin{:});
    if ~isa(obj, 'aces.actuator.ActuatorModel') || ~isscalar(obj)
        error('aces:InvalidSubsystem', ...
            'The constructor must return a scalar aces.actuator.ActuatorModel.')
    end
else
    mustBeTextScalar(spec)
    switch spec
        case {"Direct", "DirectActuator"}
            obj = aces.actuator.DirectActuator(varargin{:});
        case {"FirstOrder", "FirstOrderActuator"}
            obj = aces.actuator.FirstOrderActuator(varargin{:});
        otherwise
            error('aces:UnknownModel', 'Unknown built-in actuator model "%s".', spec)
    end
end
end
