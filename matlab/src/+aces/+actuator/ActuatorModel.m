classdef (Abstract) ActuatorModel
    % Base class for deterministic actuator models.
    % The caller supplies the current state as a column with `NumStates` rows.
    % Both the command and the physical output have `NumChannels` rows.
    % Subclasses implement `dynamics` and `output`.

    properties (SetAccess=immutable)
        NumStates
        NumChannels
    end

    methods (Abstract)
        f_act = dynamics(obj, x_act, v_r, omega_r, u)
        delta = output(obj, x_act, v_r, omega_r, u)
    end

    methods (Access=protected)
        function obj = ActuatorModel(numStates, numChannels)
            validateattributes(numStates, {'numeric'}, ...
                {'scalar','real','finite','integer','nonnegative'}, 'aces.actuator.ActuatorModel', 'numStates')
            validateattributes(numChannels, {'numeric'}, ...
                {'scalar','real','finite','integer','positive'}, 'aces.actuator.ActuatorModel', 'numChannels')
            obj.NumStates = numStates;
            obj.NumChannels = numChannels;
        end
    end
end
