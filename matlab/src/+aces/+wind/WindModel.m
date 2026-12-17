classdef (Abstract) WindModel
    % Base class for wind models with external state and explicit noise inputs.
    % All three maps take the current wind state, decoded rigid-body state
    % and time. The caller supplies any Wiener increments separately.

    properties (SetAccess=immutable)
        NumStates
        NumNoiseInputs
    end

    methods (Abstract)
        f_w = drift(obj, x_w, x_rb, t)
        sigma_w = diffusion(obj, x_w, x_rb, t)
        w_gen = output(obj, x_w, x_rb, t)
    end

    methods (Access=protected)
        function obj = WindModel(numStates, numNoiseInputs)
            counts = {'scalar','real','finite','integer','nonnegative'};
            validateattributes(numStates, {'numeric'}, counts, 'aces.wind.WindModel', 'numStates')
            validateattributes(numNoiseInputs, {'numeric'}, counts, 'aces.wind.WindModel', 'numNoiseInputs')
            obj.NumStates = double(numStates);
            obj.NumNoiseInputs = double(numNoiseInputs);
        end
    end
end
