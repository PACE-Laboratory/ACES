classdef LinearStateFeedback < aces.control.ControllerModel
    % Static negative feedback on the state estimate xhat.
    % LinearStateFeedback(K, u_ref, x_ref) takes one row of K per command
    % and one column per estimated coordinate. Reference vectors may be
    % rows or columns. Use zeros(0,1) for the controller state.

    properties (SetAccess=immutable)
        K
        u_ref
        x_ref
    end

    methods
        function obj = LinearStateFeedback(K, u_ref, x_ref)
            name = 'aces.control.LinearStateFeedback';
            types = {'single','double'};
            validateattributes(u_ref, types, {'real','finite','vector'}, name, 'u_ref')
            validateattributes(x_ref, types, {'real','finite','vector'}, name, 'x_ref')
            validateattributes(K, types, {'real','finite','size',[numel(u_ref) numel(x_ref)]}, name, 'K')
            obj@aces.control.ControllerModel(0, numel(u_ref));
            obj.K = K;
            obj.u_ref = u_ref(:);
            obj.x_ref = x_ref(:);
        end

        function f_ctrl = dynamics(obj, x_ctrl, ~, ~)
            obj.checkState(x_ctrl)
            f_ctrl = x_ctrl;
        end

        function u = output(obj, x_ctrl, xhat, ~)
            obj.checkState(x_ctrl)
            validateattributes(xhat, {'single','double'}, {'real','finite','size',size(obj.x_ref)}, ...
                'aces.control.LinearStateFeedback', 'xhat')
            u = -obj.K*(xhat - obj.x_ref) + obj.u_ref;
        end
    end
end
