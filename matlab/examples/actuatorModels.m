% From matlab/, run addpath('src','examples') and then actuatorModels.
builtIn = aces.actuator.FirstOrderActuator(0.5);
f = @(x_act, ~, ~, u, p) (u - x_act) / p.tau;
h = @(x_act, ~, ~, ~, ~) x_act;
byFunction = aces.actuator.FunctionActuator(1, 1, f, h, struct('tau', 0.5), ...
    DirectFeedthrough=false);
custom = RateLimitedActuator(0.5, 1);

v_r = [20; 0; 0];
omega_r = zeros(3,1);
for selection = {builtIn, byFunction, custom}
    model = aces.AircraftModel(RigidBody=struct('NumStates', 13), Actuator=selection{1});
    x = zeros(model.NumStates, 1);
    x(model.Layout.Actuator) = 0.25;
    states = aces.stateComponents(model, x);
    delta = model.Actuator.output(states.Actuator, v_r, omega_r);
    u = 1;
    xdot = model.Actuator.dynamics(states.Actuator, v_r, omega_r, u);
    fprintf('%s  delta = %g  xdot = %g\n', class(model.Actuator), delta, xdot)
end
