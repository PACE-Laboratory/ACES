classdef FunctionWind < aces.wind.WindModel
    % Define wind maps with scalar function handles.
    % `FunctionWind(numStates, numNoiseInputs, f_w, sigma_w, h_w, parameters)`
    % takes nonnegative integer scalar counts n_w and m_w, followed by three handles.
    % Each receives `(x_w, x_rb, t, parameters)` as described by WindModel
    % plus a fixed value such as a scalar or struct (default `[]`).
    % Return finite real single or double arrays. f_w returns n_w-by-1 drift,
    % sigma_w returns n_w-by-m_w diffusion and h_w returns 6-by-1 [w; omega_w].
    % For deterministic wind use m_w = 0 and return zeros(n_w,0) from sigma_w.

    properties (SetAccess=immutable)
        Parameters
    end

    properties (Access=private)
        DriftFunction
        DiffusionFunction
        OutputFunction
    end

    methods
        function obj = FunctionWind(numStates, numNoiseInputs, f_w, sigma_w, h_w, parameters)
            arguments
                numStates
                numNoiseInputs
                f_w (1,1) function_handle
                sigma_w (1,1) function_handle
                h_w (1,1) function_handle
                parameters = []
            end
            obj@aces.wind.WindModel(numStates, numNoiseInputs);
            obj.DriftFunction = f_w;
            obj.DiffusionFunction = sigma_w;
            obj.OutputFunction = h_w;
            obj.Parameters = parameters;
        end

        function f_w = drift(obj, x_w, x_rb, t)
            % Evaluate the drift and check its state dimension.
            checkRigidBodyState(x_rb)
            f_w = obj.DriftFunction(x_w, x_rb, t, obj.Parameters);
            validateattributes(f_w, {'single','double'}, {'real','finite','size',[obj.NumStates 1]}, ...
                'aces.wind.FunctionWind', 'f_w')
        end

        function sigma_w = diffusion(obj, x_w, x_rb, t)
            % Evaluate the diffusion and check its state and noise dimensions.
            checkRigidBodyState(x_rb)
            sigma_w = obj.DiffusionFunction(x_w, x_rb, t, obj.Parameters);
            validateattributes(sigma_w, {'single','double'}, ...
                {'real','finite','size',[obj.NumStates obj.NumNoiseInputs]}, ...
                'aces.wind.FunctionWind', 'sigma_w')
        end

        function w_gen = output(obj, x_w, x_rb, t)
            % Evaluate the generalized wind velocity and check the six-row column.
            checkRigidBodyState(x_rb)
            w_gen = obj.OutputFunction(x_w, x_rb, t, obj.Parameters);
            validateattributes(w_gen, {'single','double'}, {'real','finite','size',[6 1]}, ...
                'aces.wind.FunctionWind', 'w_gen')
        end
    end
end
