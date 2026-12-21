classdef RateLimitedActuator < aces.actuator.ActuatorModel
    %RATELIMITEDACTUATOR Example of a downstream single-channel value class.

    properties (SetAccess=immutable)
        Tau
        MaxRate
    end

    methods
        function obj = RateLimitedActuator(tau, maxRate)
            obj@aces.actuator.ActuatorModel(1, 1);
            validateattributes(tau, {'double'}, {'scalar','real','positive','finite'})
            validateattributes(maxRate, {'double'}, {'scalar','real','positive','finite'})
            obj.Tau = tau;
            obj.MaxRate = maxRate;
        end

        function f_act = dynamics(obj, x_act, ~, ~, u)
            rate = (u - x_act) / obj.Tau;
            f_act = min(max(rate, -obj.MaxRate), obj.MaxRate);
        end

        function delta = output(~, x_act, ~, ~, ~)
            delta = x_act;
        end
    end
end
