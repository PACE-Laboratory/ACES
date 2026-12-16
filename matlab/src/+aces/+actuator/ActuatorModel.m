classdef (Abstract) ActuatorModel
    %ACTUATORMODEL Fixed dimensions and maps of a deterministic actuator.
    %   Subclasses implement dynamics and output. State lives in the caller.
    %   Commands and physical outputs share the same channel count.

    properties (SetAccess=immutable)
        NumStates
        NumChannels
    end

    methods (Abstract)
        xdot = dynamics(obj, x_act, v_r, omega_r, u)
        delta = output(obj, x_act, v_r, omega_r, u)
    end

    methods (Access=protected)
        function obj = ActuatorModel(numStates, numChannels,)
            validateattributes(numStates, {'numeric'}, ...
                {'scalar','real','finite','integer','nonnegative'}, 'aces.actuator.ActuatorModel', 'numStates')
            validateattributes(numChannels, {'numeric'}, ...
                {'scalar','real','finite','integer','positive'}, 'aces.actuator.ActuatorModel', 'numChannels')
            obj.NumStates = numStates;
            obj.NumChannels = numChannels;
        end
    end
end
