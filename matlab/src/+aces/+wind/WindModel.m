classdef (Abstract) WindModel
    % Wind maps with external state. Call drift, diffusion and output with
    % `(x_w, x_rb, t)`, even when a particular model ignores an input.
    % `x_w` is a NumStates-by-1 column, empty (0-by-1) for stateless wind.
    % `x_rb` is the n_rb-by-1 rigid-body state column from states.RigidBody.
    % Its order is [s; attitude coordinates; v; omega]. Use the rigid body's
    % Attitude setting for models that need the body-to-NED rotation.
    % `t` is a nonnegative scalar in seconds. Use finite real single or double
    % values for these signals and the results.
    % Drift has the size of x_w. Diffusion is NumStates-by-NumNoiseInputs.
    % Output is [w; omega_w], a 6-by-1 column in NED and body axes respectively.
    % The solver handles Wiener increments outside these maps.

    properties (SetAccess=immutable)
        NumStates
        NumNoiseInputs
    end

    methods (Abstract)
        f_w = drift(obj, x_w, x_rb, t)
        sigma_w = diffusion(obj, x_w, x_rb, t)
        w_gen = output(obj, x_w, x_rb, t)
    end

    methods (Access=protected)
        function obj = WindModel(numStates, numNoiseInputs)
            counts = {'scalar','real','finite','integer','nonnegative'};
            validateattributes(numStates, {'numeric'}, counts, 'aces.wind.WindModel', 'numStates')
            validateattributes(numNoiseInputs, {'numeric'}, counts, 'aces.wind.WindModel', 'numNoiseInputs')
            obj.NumStates = double(numStates);
            obj.NumNoiseInputs = double(numNoiseInputs);
        end
    end
end
