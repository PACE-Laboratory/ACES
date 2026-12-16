function layout = stateLayout(model)
%STATELAYOUT Build one-based indices in the order defined in docs/theory/simulation.md.
%   The aircraft constructor stores the result in model.Layout.
%   Stateless subsystems have index set [].

% Validate arguments
arguments
    model (1,1) aces.AircraftModel
end

% State component names
names = {'RigidBody', 'Aerodynamics', 'Actuator', 'Estimator', ...
         'Controller', 'Wind', 'Residual', 'Measurement'};

% Loop through state components to determine state vector layout (indices)
count = 0; % total number of states
for k = 1:numel(names)

    % Initialize for current subsystem
    name = names{k};
    subsystem = model.(name);
    layout.(name) = [];

    % If there is no subsystem, continue to the next
    if isequal(subsystem, [])
        continue
    end

    % TODO: validate subsystem and determine number of states
    if ~isscalar(subsystem) || isa(subsystem, 'handle') || ...
            ~(isfield(subsystem, 'NumStates') || isprop(subsystem, 'NumStates'))
        error('aces:InvalidSubsystem', ...
            '%s must be a scalar struct or value object with NumStates.', name)
    end
    validateattributes(subsystem.NumStates, {'numeric'}, ...
        {'scalar','real','finite','integer','nonnegative'}, ...
        'aces.stateLayout', [name '.NumStates'])
    n = double(subsystem.NumStates);
    if n > 0
        layout.(name) = count + (1:n);
        count = count + n;
    end
end
layout.NumStates = count;
end
