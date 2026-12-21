classdef Environment < aces.environment.EnvironmentModel
    % Compose a Gravity model evaluated at position s and a Density
    % model evaluated at MSL altitude h. Set h0 to the MSL altitude (m)
    % of the NED origin. Defaults are UniformGravity, ConstantDensity
    % and a sea-level origin. Either component can instead be a function
    % handle. Handles always receive the full 3-by-1 NED position s (m).
    % Only altitude-based density objects use h0.

    properties (SetAccess=immutable)
        Gravity
        Density
        h0
    end

    methods
        function obj = Environment(options)
            arguments
                options.Gravity (1,1) = aces.environment.UniformGravity()
                options.Density (1,1) = aces.environment.ConstantDensity()
                options.h0 (1,1) {mustBeFloat,mustBeReal,mustBeFinite} = 0
            end
            mustBeComponent(options.Gravity, 'gravity')
            mustBeComponent(options.Density, 'density')
            obj.Gravity = options.Gravity;
            obj.Density = options.Density;
            obj.h0 = options.h0;
        end

        function g = gravity(obj, s)
            % Return NED gravity at position s.
            if isa(obj.Gravity, 'function_handle')
                checkPosition(s)
                g = obj.Gravity(s);
            else
                g = obj.Gravity.gravity(s);
            end
            validateattributes(g, {'single','double'}, {'real','finite','size',[3 1]}, ...
                'aces.environment.Environment', 'g')
        end

        function rho = density(obj, s)
            % Evaluate a spatial field or an altitude-based atmosphere.
            if isa(obj.Density, 'function_handle')
                checkPosition(s)
                rho = obj.Density(s);
            else
                h = aces.environment.altitude(s, obj.h0);
                rho = obj.Density.density(h);
            end
            validateattributes(rho, {'single','double'}, {'real','finite','scalar','nonnegative'}, ...
                'aces.environment.Environment', 'rho')
        end
    end
end

function mustBeComponent(component, method)
if ~isa(component, 'function_handle') && ...
        (~isobject(component) || isa(component, 'handle') || ~ismethod(component, method))
    error('aces:InvalidSubsystem', ...
        'Supply a function handle or a value object with a %s method.', method)
end
end

function checkPosition(s)
validateattributes(s, {'single','double'}, {'real','finite','size',[3 1]}, ...
    'aces.environment.Environment', 's')
end
