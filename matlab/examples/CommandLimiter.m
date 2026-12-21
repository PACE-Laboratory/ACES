classdef CommandLimiter < aces.control.ControllerModel
    % Limit each command without changing the wrapped controller's dynamics.

    properties (SetAccess=immutable)
        Controller
        Limit
    end

    methods
        function obj = CommandLimiter(controller, limit)
            arguments
                controller (1,1) aces.control.ControllerModel
                limit (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
            end
            obj@aces.control.ControllerModel(controller.NumStates, controller.NumChannels);
            obj.Controller = controller;
            obj.Limit = limit;
        end

        function f_ctrl = dynamics(obj, x_ctrl, xhat, t)
            f_ctrl = obj.Controller.dynamics(x_ctrl, xhat, t);
        end

        function u = output(obj, x_ctrl, xhat, t)
            u = obj.Controller.output(x_ctrl, xhat, t);
            u = max(-obj.Limit, min(obj.Limit, u));
        end
    end
end
