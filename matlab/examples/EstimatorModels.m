% From matlab/, run addpath('src','examples') and then EstimatorModels.
% Compare three ways of using the same measured velocity in body axes (m/s).

body = aces.rigidbody.RigidBody(2, eye(3));
y_meas = [18; 2; -1];
t = 0;

% Pass all three components through or select only forward velocity.
identity = aces.estimatorModel("Identity", 3);
forward = aces.estimatorModel(0, 3, 1, @(x_est, ~, ~) x_est, ...
    @(~, y_meas, ~) y_meas(1));

% Low-pass filter the forward component with one external state.
tau = 0.5;  % seconds
f_est = @(x_est, y_meas, ~) (y_meas(1) - x_est)/tau;
h_est = @(x_est, ~, ~) x_est;
filtered = aces.estimatorModel(1, 3, 1, f_est, h_est);

choices = {
    'All components',    identity
    'Forward only',      forward
    'Filtered forward',  filtered
};
for j = 1:size(choices, 1)
    model = aces.AircraftModel(RigidBody=body, Estimator=choices{j,2});
    x = zeros(model.NumStates, 1);
    x(model.Layout.Estimator) = 17;
    states = aces.stateComponents(model, x);
    x_est = states.Estimator;
    xhat = model.Estimator.output(x_est, y_meas, t);
    f_est = model.Estimator.dynamics(x_est, y_meas, t);
    fprintf('%-18s  xhat = %-12s  f_est = %s\n', choices{j,1}, mat2str(xhat), mat2str(f_est))
end
