classdef FirstOrderActuator < aces.actuator.ActuatorModel
    %FIRSTORDERACTUATOR Independent first-order channels with unit gain.
    %   FirstOrderActuator(tau) takes one positive time constant per channel.
    %   FirstOrderActuator(tau, numChannels) repeats a scalar time constant.

    properties (SetAccess=immutable)
        tau
    end

    methods
        function obj = FirstOrderActuator(tau, numChannels)
            validateattributes(tau, {'numeric'}, ...
                {'vector','nonempty','real','finite','positive'}, ...
                'aces.actuator.FirstOrderActuator', 'tau')

            % NumChannels can be inferred from vector-valued tau
            % TODO: Make sure this is in the docs
            if nargin == 1
                numChannels = numel(tau);
            elseif ~isscalar(tau)
                error('aces:InvalidTimeConstant', 'Specify a scalar tau with numChannels.')
            end

            % Superclass constructor
            numStates = numChannels;
            obj@aces.actuator.ActuatorModel(numStates, numChannels, false);
        end

        function xdot = dynamics(obj, x_act, ~, ~, u)
            xdot = (u - x_act)./obj.tau;
        end

        function delta = output(~, x_act, ~, ~, ~)
            delta = x_act;
        end
    end
end
