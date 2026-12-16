classdef DirectActuator < aces.actuator.ActuatorModel
    %DIRECTACTUATOR Pass each command through without actuator state.
    %   DirectActuator(numChannels) requires a positive integer channel count.

    methods
        function obj = DirectActuator(numChannels)
            % Superclass constructor
            obj@aces.actuator.ActuatorModel(0, numChannels, true);
        end

        function xdot = dynamics(~, x_act, ~, ~, ~)
            % No dynamics; both x_act is empty.
            xdot = x_act;
        end

        function delta = output(~, ~, ~, ~, u)
            % Direct feedthrough
            delta = u;
        end
    end
end
