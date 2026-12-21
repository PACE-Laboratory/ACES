% From matlab/, run addpath('src','examples') and then MeasurementModels.
% Compare exact body rates and a gyroscope with colored error (rad/s).
body = aces.rigidbody.RigidBody(2, eye(3));
rates = body.Layout.AngularVelocity;
nominal = @(~, x, ~) x(rates);
exact = aces.measurementModel("Stateless", 3, nominal);
gyro = aces.measurementModel("OrnsteinUhlenbeck", 0.5, 0.01*eye(3), nominal);

% The identity estimator passes through the current reading in both cases.
choices = {exact, gyro};
for k = 1:numel(choices)
    model = aces.AircraftModel(RigidBody=body, Measurement=choices{k}, ...
        Estimator=aces.estimatorModel("Identity", 3));
    x = zeros(model.NumStates, 1);
    x(rates) = [0.2; 0; -0.1];
    if ~isempty(model.Layout.Measurement)
        x(model.Layout.Measurement) = [0.01; 0; -0.02];
    end
    states = aces.stateComponents(model, x);
    x_meas = states.Measurement;
    y_meas = model.Measurement.output(x_meas, x, 0);
    xhat = model.Estimator.output(states.Estimator, y_meas, 0);
    f_meas = model.Measurement.drift(x_meas, x, 0);
    sigma_meas = model.Measurement.diffusion(x_meas, x, 0);
    fprintf('xhat = %s  f_meas = %s  sigma_meas = %s\n', ...
        mat2str(xhat), mat2str(f_meas), mat2str(sigma_meas))
end
