classdef DecayingGust < aces.wind.WindModel
    % Example of a deterministic gust along the inertial down axis.
    % The wind state is the current gust speed. Tau is in seconds.

    properties (SetAccess=immutable)
        Tau
    end

    methods
        function obj = DecayingGust(tau)
            obj@aces.wind.WindModel(1, 0);
            validateattributes(tau, {'single','double'}, {'scalar','real','finite','positive'})
            obj.Tau = tau;
        end

        function f_w = drift(obj, x_w, ~, ~)
            f_w = -x_w / obj.Tau;
        end

        function sigma_w = diffusion(~, ~, ~, ~)
            sigma_w = zeros(1,0);
        end

        function w_gen = output(~, x_w, ~, ~)
            w_gen = [0; 0; x_w; 0; 0; 0];
        end
    end
end
