function obj = windModel(spec, varargin)
% Construct a scalar aces.wind.WindModel.
%   Pass "Constant" (or "ConstantWind"), "WindField", "WindGrid",
%   "FourierWind" or "ShapingFilterWind" followed by the constructor
%   arguments and any name-value options.
%
%   aces.windModel(numStates, numNoiseInputs, f_w, sigma_w, h_w, parameters)
%   calls all three handles with (x_w, x_rb, t, parameters). Omitted
%   parameters default to []. Supply the full rigid-body state column x_rb.
%
%   For a custom subclass, pass its constructor handle and arguments.

if isnumeric(spec)
    obj = aces.wind.FunctionWind(spec, varargin{:});
elseif isa(spec, 'function_handle')
    obj = spec(varargin{:});
    if ~isa(obj, 'aces.wind.WindModel') || ~isscalar(obj)
        error('aces:InvalidSubsystem', ...
            'The constructor must return a scalar aces.wind.WindModel.')
    end
else
    mustBeTextScalar(spec)
    switch spec
        case {"Constant", "ConstantWind"}
            obj = aces.wind.ConstantWind(varargin{:});
        case "WindField"
            obj = aces.wind.WindField(varargin{:});
        case "WindGrid"
            obj = aces.wind.WindField.WindGrid(varargin{:});
        case "FourierWind"
            obj = aces.wind.WindField.FourierWind(varargin{:});
        case "ShapingFilterWind"
            obj = aces.wind.ShapingFilterWind(varargin{:});
        otherwise
            error('aces:UnknownModel', 'Unknown built-in wind model "%s".', spec)
    end
end
end
