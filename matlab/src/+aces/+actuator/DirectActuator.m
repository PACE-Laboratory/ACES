classdef DirectActuator < aces.actuator.ActuatorModel
    % Pass each command through without actuator state.
    % `DirectActuator(numChannels)` requires a positive integer channel count.

    methods
        function obj = DirectActuator(numChannels)
            % Call the superclass consructor
            obj@aces.actuator.ActuatorModel(0,numChannels);
        end

        function f_act = dynamics(~,x_act,~,~,~)
            % Return the empty state column as the derivative.
            f_act = x_act;
        end

        function delta = output(~,~,~,~,u)
            % Return the current command `u` unchanged.
            delta = u;
        end
    end
end
