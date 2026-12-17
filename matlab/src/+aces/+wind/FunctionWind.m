classdef FunctionWind < aces.wind.WindModel
    % Define wind drift, diffusion and output with function handles.
    % `FunctionWind(numStates, numNoiseInputs, f, sigma, h, parameters)`
    % calls each handle with `(x_w, x_rb, t, parameters)`.
    % The optional parameters argument defaults to `[]`.

    properties (SetAccess=immutable)
        Parameters
    end

    properties (Access=private)
        DriftFunction
        DiffusionFunction
        OutputFunction
    end

    methods
        function obj = FunctionWind(numStates, numNoiseInputs, f, sigma, h, parameters)
            arguments
                numStates
                numNoiseInputs
                f (1,1) function_handle
                sigma (1,1) function_handle
                h (1,1) function_handle
                parameters = []
            end
            obj@aces.wind.WindModel(numStates, numNoiseInputs);
            obj.DriftFunction = f;
            obj.DiffusionFunction = sigma;
            obj.OutputFunction = h;
            obj.Parameters = parameters;
        end

        function f_w = drift(obj, x_w, x_rb, t)
            % Evaluate the drift and check its state dimension.
            f_w = obj.DriftFunction(x_w, x_rb, t, obj.Parameters);
            validateattributes(f_w, {'single','double'}, {'real','finite','size',[obj.NumStates 1]}, ...
                'aces.wind.FunctionWind', 'f_w')
        end

        function sigma_w = diffusion(obj, x_w, x_rb, t)
            % Evaluate the diffusion and check its state and noise dimensions.
            sigma_w = obj.DiffusionFunction(x_w, x_rb, t, obj.Parameters);
            validateattributes(sigma_w, {'single','double'}, ...
                {'real','finite','size',[obj.NumStates obj.NumNoiseInputs]}, ...
                'aces.wind.FunctionWind', 'sigma_w')
        end

        function w_gen = output(obj, x_w, x_rb, t)
            % Evaluate the generalized wind velocity and check the six-row column.
            w_gen = obj.OutputFunction(x_w, x_rb, t, obj.Parameters);
            validateattributes(w_gen, {'single','double'}, {'real','finite','size',[6 1]}, ...
                'aces.wind.FunctionWind', 'w_gen')
        end
    end
end
