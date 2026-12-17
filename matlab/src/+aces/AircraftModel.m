classdef AircraftModel
    %AIRCRAFTMODEL Selected subsystems and their fixed simulation state layout.
    %   model = aces.AircraftModel(RigidBody=body, Actuator=act, ...)
    %   Each state block has a NumStates field or property. Omitted optional
    %   blocks occupy no indices. The environment is always stateless.
    %   Use model.Layout to index a separate state column vector.
    %   For aces.rigidbody.RigidBody, the attitude rows of the full state are
    %   model.Layout.RigidBody(model.RigidBody.Layout.Attitude).
    %   Supply an aces.actuator.ActuatorModel to evaluate actuator maps.
    %   Supply an aces.wind.WindModel to evaluate wind maps.

    properties (SetAccess=immutable)
        RigidBody
        Environment
        Aerodynamics
        Actuator
        Estimator
        Controller
        Wind
        Residual
        Measurement
        Layout
    end

    properties (Dependent, SetAccess=private)
        NumStates
    end

    methods
        function model = AircraftModel(options)
            arguments
                options.RigidBody
                options.Environment = []
                options.Aerodynamics = []
                options.Actuator = []
                options.Estimator = []
                options.Controller = []
                options.Wind = []
                options.Residual = []
                options.Measurement = []
            end

            if ~isfield(options, 'RigidBody') || isempty(options.RigidBody)
                error('aces:MissingRigidBody', 'A rigid-body model is required.')
            end
            env = options.Environment;
            if ~isempty(env) && (~isscalar(env) || isa(env, 'handle'))
                error('aces:InvalidSubsystem', 'Environment must be a scalar value.')
            end
            if ~isempty(env)
                for field = ["NumStates", "NumNoiseInputs"]
                    if (isfield(env, field) || isprop(env, field)) && ~isequal(env.(field), 0)
                        error('aces:StatefulEnvironment', ...
                            'Environment must have zero states and zero Wiener inputs.')
                    end
                end
            end
            model.RigidBody = options.RigidBody;
            model.Environment = options.Environment;
            model.Aerodynamics = options.Aerodynamics;
            model.Actuator = options.Actuator;
            model.Estimator = options.Estimator;
            model.Controller = options.Controller;
            model.Wind = options.Wind;
            model.Residual = options.Residual;
            model.Measurement = options.Measurement;
            model.Layout = aces.stateLayout(model);
        end

        function n = get.NumStates(model)
            n = model.Layout.NumStates;
        end
    end
end
