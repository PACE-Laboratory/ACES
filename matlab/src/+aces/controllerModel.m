function obj = controllerModel(spec, varargin)
% Construct a scalar aces.control.ControllerModel.
%   Pass "LinearStateFeedback" or "LinearOutputFeedback" followed by
%   the arguments of the corresponding constructor.
%
%   aces.controllerModel(numStates, numChannels, f_ctrl, h_ctrl) calls
%   both handles with (x_ctrl, xhat, t). Supply fixed parameters after
%   h_ctrl to pass a fourth argument to both handles.
%
%   For a custom subclass, pass its constructor handle and arguments.

if isnumeric(spec)
    obj = aces.control.FunctionController(spec, varargin{:});
elseif isa(spec, 'function_handle')
    obj = spec(varargin{:});
    if ~isa(obj, 'aces.control.ControllerModel') || ~isscalar(obj)
        error('aces:InvalidSubsystem', ...
            'The constructor must return a scalar aces.control.ControllerModel.')
    end
else
    mustBeTextScalar(spec)
    switch spec
        case "LinearStateFeedback"
            obj = aces.control.LinearStateFeedback(varargin{:});
        case "LinearOutputFeedback"
            obj = aces.control.LinearOutputFeedback(varargin{:});
        otherwise
            error('aces:UnknownModel', 'Unknown built-in controller model "%s".', spec)
    end
end
end
