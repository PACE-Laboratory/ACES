% From matlab/, run addpath('src','examples') and then windModels.
% Compare a steady downdraft with two ways to model a decaying gust.
steady = aces.wind.ConstantWind([0; 0; 2]);
f = @(x_w, ~, ~, tau) -x_w / tau;
sigma = @(~, ~, ~, ~) zeros(1,0);
h = @(x_w, ~, ~, ~) [0; 0; x_w; 0; 0; 0];
byFunction = aces.wind.FunctionWind(1, 0, f, sigma, h, 4);
custom = DecayingGust(4);

body = aces.rigidbody.RigidBody(2, diag([1 2 3]));
for selection = {steady, byFunction, custom}
    model = aces.AircraftModel(RigidBody=body, Wind=selection{1});
    x = zeros(model.NumStates, 1);
    x(model.Layout.RigidBody) = [zeros(6,1); 20; 0; 0; zeros(3,1)];
    x(model.Layout.Wind) = 2;
    states = aces.stateComponents(model, x);
    x_rb = model.RigidBody.stateView(states.RigidBody);
    w_gen = model.Wind.output(states.Wind, x_rb, 0);
    f_w = model.Wind.drift(states.Wind, x_rb, 0);
    [v_r, omega_r] = aces.wind.windTriangle(x_rb, w_gen);
    fprintf('%s  drift = %s  v_r = %s  omega_r = %s\n', ...
        class(model.Wind), mat2str(f_w), mat2str(v_r), mat2str(omega_r))
end
