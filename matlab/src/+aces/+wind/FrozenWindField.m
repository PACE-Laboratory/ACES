classdef FrozenWindField < aces.wind.WindModel
    % Evaluate a prescribed wind field and its spatial gradient.
    % `FrozenWindField(W, grad_W, gradientToAngular)` takes two inertial
    % field functions of (s, t) and an optional body-frame gradient map.
    % The default map uses the fixed-wing approximation.

    properties (SetAccess=immutable)
        W
        grad_W
        GradientToAngular
    end

    methods
        function obj = FrozenWindField(W, grad_W, gradientToAngular)
            arguments
                W (1,1) function_handle
                grad_W (1,1) function_handle
                gradientToAngular (1,1) function_handle = @aces.wind.fixedWingAngularVelocity
            end
            obj@aces.wind.WindModel(0, 0);
            obj.W = W;
            obj.grad_W = grad_W;
            obj.GradientToAngular = gradientToAngular;
        end

        function f_w = drift(~, x_w, ~, ~)
            % Return the empty state column.
            f_w = x_w;
        end

        function sigma_w = diffusion(~, ~, ~, ~)
            % There are no states or noise inputs.
            sigma_w = zeros(0,0);
        end

        function w_gen = output(obj, ~, x_rb, t)
            % Evaluate the inertial wind and map its body-frame gradient to angular wind.
            w = obj.W(x_rb.s, t);
            inertialGradient = obj.grad_W(x_rb.s, t);
            validateattributes(w, {'single','double'}, {'real','finite','size',[3 1]}, ...
                'aces.wind.FrozenWindField', 'W(s,t)')
            validateattributes(inertialGradient, {'single','double'}, {'real','finite','size',[3 3]}, ...
                'aces.wind.FrozenWindField', 'grad_W(s,t)')
            Phi_W = aces.wind.bodyWindGradient(inertialGradient, x_rb.R_IB);
            omega_w = obj.GradientToAngular(Phi_W);
            validateattributes(omega_w, {'single','double'}, {'real','finite','size',[3 1]}, ...
                'aces.wind.FrozenWindField', 'omega_w')
            w_gen = [w; omega_w];
        end
    end
end
