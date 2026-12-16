function states = stateComponents(model, x)
%STATECOMPONENTS Extract each subsystem column from a single simulation state.
%   Field names match model.Layout. Empty blocks have size 0-by-1.

arguments
    model (1,1) aces.AircraftModel
    x
end

layout = model.Layout;
validateattributes(x, {'numeric'}, {'real','size',[layout.NumStates, 1]}, ...
    'aces.stateComponents', 'x')
states.RigidBody = x(layout.RigidBody, :);
states.Aerodynamics = x(layout.Aerodynamics, :);
states.Actuator = x(layout.Actuator, :);
states.Estimator = x(layout.Estimator, :);
states.Controller = x(layout.Controller, :);
states.Wind = x(layout.Wind, :);
states.Residual = x(layout.Residual, :);
states.Measurement = x(layout.Measurement, :);
end
