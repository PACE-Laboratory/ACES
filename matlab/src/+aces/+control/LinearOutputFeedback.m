classdef LinearOutputFeedback < aces.control.ControllerModel
    % Linear dynamic feedback on a measured output y.
    % LinearOutputFeedback(A_ctrl, B_ctrl, C_ctrl, D_ctrl, u_ref, y_ref)
    % uses xhat as y. Supply a final function handle measurement(xhat, t)
    % to select another feedback column.
    % A_ctrl is square. The lengths of u_ref and y_ref give the number of
    % commands and measurements. References may be rows or columns.

    properties (SetAccess=immutable)
        A_ctrl
        B_ctrl
        C_ctrl
        D_ctrl
        u_ref
        y_ref
        Measurement
    end

    methods
        function obj = LinearOutputFeedback(A_ctrl, B_ctrl, C_ctrl, D_ctrl, u_ref, y_ref, measurement)
            arguments
                A_ctrl
                B_ctrl
                C_ctrl
                D_ctrl
                u_ref
                y_ref
                measurement (1,1) function_handle = @(xhat, ~) xhat
            end
            name = 'aces.control.LinearOutputFeedback';
            types = {'single','double'};
            n_ctrl = size(A_ctrl, 1);
            p_ctrl = numel(u_ref);
            n_y = numel(y_ref);
            validateattributes(u_ref, types, {'real','finite','vector'}, name, 'u_ref')
            validateattributes(y_ref, types, {'real','finite','vector'}, name, 'y_ref')
            validateattributes(A_ctrl, types, {'real','finite','square'}, name, 'A_ctrl')
            validateattributes(B_ctrl, types, {'real','finite','size',[n_ctrl n_y]}, name, 'B_ctrl')
            validateattributes(C_ctrl, types, {'real','finite','size',[p_ctrl n_ctrl]}, name, 'C_ctrl')
            validateattributes(D_ctrl, types, {'real','finite','size',[p_ctrl n_y]}, name, 'D_ctrl')
            obj@aces.control.ControllerModel(n_ctrl, p_ctrl);
            obj.A_ctrl = A_ctrl;
            obj.B_ctrl = B_ctrl;
            obj.C_ctrl = C_ctrl;
            obj.D_ctrl = D_ctrl;
            obj.u_ref = u_ref(:);
            obj.y_ref = y_ref(:);
            obj.Measurement = measurement;
        end

        function f_ctrl = dynamics(obj,x_ctrl,xhat,t)
            obj.checkState(x_ctrl)
            delta_y = obj.outputPerturbation(xhat,t);
            f_ctrl = obj.A_ctrl*x_ctrl + obj.B_ctrl*delta_y;
        end

        function u = output(obj,x_ctrl,xhat,t)
            obj.checkState(x_ctrl)
            delta_y = obj.outputPerturbation(xhat,t);
            u = obj.u_ref + obj.C_ctrl*x_ctrl + obj.D_ctrl*delta_y;
        end
    end

    methods (Access=private)
        function delta_y = outputPerturbation(obj,xhat,t)
            y = obj.Measurement(xhat,t);
            validateattributes(y, {'single','double'}, {'real','finite','size',size(obj.y_ref)}, ...
                'aces.control.LinearOutputFeedback', 'y')
            delta_y = y - obj.y_ref;
        end
    end
end
