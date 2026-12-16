function [layout, numNoiseInputs] = stateLayout(model)
%STATELAYOUT Build one-based indices in the order defined in docs/theory/simulation.md.
%   The aircraft constructor stores the results in model.Layout and
%   model.NumNoiseInputs. Stateless subsystems have index set [].

arguments
    model (1,1) aces.AircraftModel
end

names = {'RigidBody', 'Aerodynamics', 'Actuator', 'Estimator', ...
    'Controller', 'Wind', 'Residual', 'Measurement'};
count = 0;
numNoiseInputs = 0;
for k = 1:numel(names)
    name = names{k};
    subsystem = model.(name);
    layout.(name) = [];
    if isequal(subsystem, [])
        continue
    end
    if ~isscalar(subsystem) || isa(subsystem, 'handle') || ...
            ~(isfield(subsystem, 'NumStates') || isprop(subsystem, 'NumStates'))
        error('aces:InvalidSubsystem', ...
            '%s must be a scalar struct or value object with NumStates.', name)
    end
    n = dimension(subsystem.NumStates, [name '.NumStates']);
    if n > 0
        layout.(name) = count + (1:n);
        count = count + n;
    end

    if isfield(subsystem, 'NumNoiseInputs') || isprop(subsystem, 'NumNoiseInputs')
        m = dimension(subsystem.NumNoiseInputs, [name '.NumNoiseInputs']);
        if m > 0 && ~ismember(name, {'Wind', 'Residual', 'Measurement'})
            error('aces:InvalidNoiseSource', '%s cannot have Wiener inputs.', name)
        end
        numNoiseInputs = numNoiseInputs + m;
    end
end
layout.NumStates = count;
end

function n = dimension(value, name)
    validateattributes(value, {'numeric'}, {'scalar','real','finite','integer','nonnegative'}, ...
        'aces.stateLayout', name)
    n = double(value);
end
