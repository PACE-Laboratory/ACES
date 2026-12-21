classdef FunctionActuator < aces.actuator.ActuatorModel
    % Define the actuator maps with function handles.
    % `FunctionActuator(numStates, numChannels, f_act, h_act, parameters)` calls both
    % handles with `(x_act, v_r, omega_r, u, parameters)`.
    % The optional `parameters` argument defaults to `[]`.

    properties (SetAccess=immutable)
        Parameters
    end

    properties (Access=private)
        DynamicsFunction
        OutputFunction
    end

    methods
        function obj = FunctionActuator(numStates, numChannels, f_act, h_act, parameters)
            arguments
                numStates
                numChannels
                f_act (1,1) function_handle
                h_act (1,1) function_handle
                parameters = []
            end
            obj@aces.actuator.ActuatorModel(numStates,numChannels);
            obj.DynamicsFunction = f_act;
            obj.OutputFunction = h_act;
            obj.Parameters = parameters;
        end

        function f_act = dynamics(obj, x_act, v_r, omega_r, u)
            % Evaluate `f_act` and check that the derivative is a column with `NumStates` rows.
            f_act = obj.DynamicsFunction(x_act, v_r, omega_r, u, obj.Parameters);
            checkColumn(f_act, obj.NumStates, 'f_act')
        end

        function delta = output(obj, x_act, v_r, omega_r, u)
            % Evaluate `h_act` and check that the output is a column with `NumChannels` rows.
            delta = obj.OutputFunction(x_act, v_r, omega_r, u, obj.Parameters);
            checkColumn(delta, obj.NumChannels, 'delta')
        end
    end
end

% TODO: Once there is a minimum working example, consider removing checkColumn for efficiency
function checkColumn(value, n, name)
    if ~isfloat(value) || ~isreal(value) || ~isequal(size(value), [n 1]) || ~all(isfinite(value))
        error('aces:InvalidActuatorSignal', ...
            '%s must be a finite real %d-by-1 floating-point column.', name, n)
    end
end
