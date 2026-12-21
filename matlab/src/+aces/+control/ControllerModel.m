classdef (Abstract) ControllerModel
    % Causal controller with an external state and a fixed command dimension.
    % Both maps take (x_ctrl, xhat, t). Use finite real single
    % or double columns and scalar time t in seconds. The feedback vector
    % xhat contains all quantities selected for feedback. The controller
    % state x_ctrl and derivative f_ctrl have NumStates rows, zero for
    % static feedback. Command u has NumChannels rows.

    properties (SetAccess=immutable)
        NumStates
        NumChannels
    end

    methods (Abstract)
        f_ctrl = dynamics(obj, x_ctrl, xhat, t)
        u = output(obj, x_ctrl, xhat, t)
    end

    methods (Access=protected)
        function obj = ControllerModel(numStates, numChannels)
            name = 'aces.control.ControllerModel';
            validateattributes(numStates, {'numeric'}, ...
                {'scalar','real','finite','integer','nonnegative'}, name, 'numStates')
            validateattributes(numChannels, {'numeric'}, ...
                {'scalar','real','finite','integer','positive'}, name, 'numChannels')
            obj.NumStates = double(numStates);
            obj.NumChannels = double(numChannels);
        end

        function checkState(obj, x_ctrl)
            validateattributes(x_ctrl, {'single','double'}, ...
                {'real','finite','size',[obj.NumStates 1]}, 'aces.control.ControllerModel', 'x_ctrl')
        end
    end
end
