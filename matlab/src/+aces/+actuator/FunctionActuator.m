classdef FunctionActuator < aces.actuator.ActuatorModel
    %FUNCTIONACTUATOR Define the two actuator maps with function handles.
    %   FunctionActuator(numStates, numChannels, f, h, parameters)
    %   Both maps take (x_act, v_r, omega_r, u, parameters).
    %   Use DirectFeedthrough=false when h is independent of u.

    properties (SetAccess=immutable)
        Parameters
    end

    properties (Access=private)
        DynamicsFunction
        OutputFunction
    end

    methods
        function obj = FunctionActuator(numStates, numChannels, f, h, parameters)
            arguments
                numStates
                numChannels
                f (1,1) function_handle
                h (1,1) function_handle
                parameters = []
            end
            obj@aces.actuator.ActuatorModel(numStates, numChannels);
            obj.DynamicsFunction = f;
            obj.OutputFunction = h;
            obj.Parameters = parameters;
        end

        function xdot = dynamics(obj, x_act, v_r, omega_r, u)
            xdot = obj.DynamicsFunction(x_act, v_r, omega_r, u, obj.Parameters);
            checkColumn(xdot, obj.NumStates, 'xdot')
        end

        function delta = output(obj, x_act, v_r, omega_r, u)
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
