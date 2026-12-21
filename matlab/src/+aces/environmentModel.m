function obj = environmentModel(spec, varargin)
% Construct a scalar aces.environment.EnvironmentModel.
%   aces.environmentModel() uses uniform gravity and constant density.
%   Pass "Environment" followed by Gravity, Density and h0 name-value
%   arguments to select components and the NED origin altitude in m.
%   Pass "Function", h_g, h_rho for two maps of NED position s alone.
%   For a custom subclass, pass its constructor handle and arguments.

if nargin == 0
    spec = "Environment";
end
if isa(spec, 'function_handle')
    obj = spec(varargin{:});
    if ~isa(obj, 'aces.environment.EnvironmentModel') || ~isscalar(obj)
        error('aces:InvalidSubsystem', ...
            'The constructor must return a scalar aces.environment.EnvironmentModel.')
    end
else
    mustBeTextScalar(spec)
    switch spec
        case "Environment"
            obj = aces.environment.Environment(varargin{:});
        case "Function"
            if numel(varargin) ~= 2 || ~all(cellfun(@(f) isa(f, 'function_handle'), varargin))
                error('aces:InvalidSubsystem', 'Supply two position maps h_g and h_rho.')
            end
            obj = aces.environment.Environment(Gravity=varargin{1}, Density=varargin{2});
        otherwise
            error('aces:UnknownModel', 'Unknown built-in environment model "%s".', spec)
    end
end
end
