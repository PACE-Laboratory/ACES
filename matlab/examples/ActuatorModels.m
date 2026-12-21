% From matlab/, run addpath('src','examples') and then ActuatorModels.
% Compare the physical output and its response to a unit command.

%% Built-in models. The direct actuator needs no state.
direct = aces.actuatorModel("Direct", 1);
builtIn = aces.actuatorModel("FirstOrder", 0.5);
shared = aces.actuatorModel("FirstOrder", 0.5, 2);  % Two channels, same lag (s)
separate = aces.actuatorModel("FirstOrder", [0.5; 1]);  % One lag per channel

%% Define a single lag with handles or add a rate limit in a value class.
f_act = @(x_act, ~, ~, u, p) (u - x_act) / p.tau;
h_act = @(x_act, ~, ~, ~, ~) x_act;
byFunction = aces.actuatorModel(1, 1, f_act, h_act, struct('tau', 0.5));
custom = aces.actuatorModel(@RateLimitedActuator, 0.5, 1);

%% Start every dynamic channel at 0.25. The custom rate is capped at 1/s.
body = aces.rigidbody.RigidBody(2, eye(3));
v_r = [20; 0; 0];       % Air-relative velocity in body axes (m/s)
omega_r = zeros(3,1);   % Air-relative angular velocity in body axes (rad/s)
choices = {
    'Direct',             direct
    'Single channel',     builtIn
    'Shared lag',         shared
    'Per-channel lags',   separate
    'Function handles',   byFunction
    'RateLimitedActuator', custom
};
for j = 1:size(choices, 1)
    model = aces.AircraftModel(RigidBody=body, Actuator=choices{j,2});
    x = zeros(model.NumStates, 1);
    x(model.Layout.Actuator) = 0.25;
    states = aces.stateComponents(model, x);
    x_act = states.Actuator;
    u = ones(model.Actuator.NumChannels, 1);
    delta = model.Actuator.output(x_act, v_r, omega_r, u);
    fprintf('%-19s  delta = %-12s  f_act = %s\n', choices{j,1}, mat2str(delta), ...
        mat2str(model.Actuator.dynamics(x_act, v_r, omega_r, u)))
end
