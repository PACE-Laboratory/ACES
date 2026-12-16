function x = initialState(model, x_rb, blocks)
%INITIALSTATE Pack initial conditions into a simulation state column.
%   x = aces.initialState(model, x_rb, Actuator=x_act, Wind=x_w)
%   Omitted blocks default to zeros. Supply real, finite column vectors.

arguments
    model (1,1) aces.AircraftModel
    x_rb
    blocks.Aerodynamics
    blocks.Actuator
    blocks.Estimator
    blocks.Controller
    blocks.Wind
    blocks.Residual
    blocks.Measurement
end

layout = model.Layout;
blocks.RigidBody = x_rb;
x = zeros(layout.NumStates, 1);
names = fieldnames(blocks);
for k = 1:numel(names)
    name = names{k};
    indices = layout.(name);
    value = blocks.(name);
    if isempty(indices) && isequal(value, [])
        continue
    end
    validateattributes(value, {'numeric'}, {'real','finite','size',[numel(indices), 1]}, ...
        'aces.initialState', name)
    x(indices) = value;
end
end
