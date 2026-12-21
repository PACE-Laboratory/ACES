classdef FirstOrderActuator < aces.actuator.ActuatorModel
    % Independent first-order channels with unit gain.
    % `FirstOrderActuator(tau)` infers the channel count from the number of
    % positive time constants in `tau` (seconds).
    % `FirstOrderActuator(tau, numChannels)` uses one scalar time constant for all channels.

    properties (SetAccess=immutable)
        tau
    end

    methods
        function obj = FirstOrderActuator(tau, numChannels)

            % Ensure tau is a valid time constant
            validateattributes(tau, {'numeric'}, ...
                {'vector','nonempty','real','finite','positive'}, ...
                'aces.actuator.FirstOrderActuator', 'tau')

            % NumChannels can be inferred from vector-valued tau
            if nargin == 1
                numChannels = numel(tau);
            elseif ~isscalar(tau)
                error('aces:InvalidTimeConstant', 'Specify a scalar tau with numChannels.')
            end

            % Superclass constructor
            numStates = numChannels;
            obj@aces.actuator.ActuatorModel(numStates, numChannels);
            obj.tau = double(tau(:));
        end

        function f_act = dynamics(obj,x_act,~,~,u)
            f_act = (u - x_act)./obj.tau;
        end

        function delta = output(~,x_act,~,~,~)
            delta = x_act;
        end
    end
end
