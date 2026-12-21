classdef FunctionController < aces.control.ControllerModel
    % Define a static or dynamic controller with function handles.
    % FunctionController(numStates, numChannels, f_ctrl, h_ctrl) calls both
    % handles with (x_ctrl, xhat, t). Supplying fixed parameters adds them
    % as the fourth callback argument. Return a numStates-row
    % derivative from f_ctrl and a numChannels-row command from h_ctrl as columns.

    properties (SetAccess=immutable)
        Parameters
    end

    properties (Access=private)
        DynamicsFunction
        OutputFunction
    end

    methods
        function obj = FunctionController(numStates, numChannels, f_ctrl, h_ctrl, parameters)
            arguments
                numStates
                numChannels
                f_ctrl (1,1) function_handle
                h_ctrl (1,1) function_handle
                parameters = []
            end
            obj@aces.control.ControllerModel(numStates, numChannels);
            if nargin == 5
                obj.DynamicsFunction = @(x_ctrl, xhat, t) f_ctrl(x_ctrl, xhat, t, parameters);
                obj.OutputFunction = @(x_ctrl, xhat, t) h_ctrl(x_ctrl, xhat, t, parameters);
            else
                obj.DynamicsFunction = f_ctrl;
                obj.OutputFunction = h_ctrl;
            end
            obj.Parameters = parameters;
        end

        function f_ctrl = dynamics(obj, x_ctrl, xhat, t)
            obj.checkState(x_ctrl)
            f_ctrl = obj.DynamicsFunction(x_ctrl, xhat, t);
            validateattributes(f_ctrl, {'single','double'}, {'real','finite','size',[obj.NumStates 1]}, ...
                'aces.control.FunctionController', 'f_ctrl')
        end

        function u = output(obj, x_ctrl, xhat, t)
            obj.checkState(x_ctrl)
            u = obj.OutputFunction(x_ctrl, xhat, t);
            validateattributes(u, {'single','double'}, {'real','finite','size',[obj.NumChannels 1]}, ...
                'aces.control.FunctionController', 'u')
        end
    end
end
