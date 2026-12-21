% From matlab/, run addpath('src','examples') and then EnvironmentModels.
% Compare air densities at a site 250 m above sea level and 1 km above it.

body = aces.rigidbody.RigidBody(2, eye(3));
h0 = 250;
exponential = aces.environment.ExponentialDensity(1.225, 0, 8500);
nasa = aces.environment.NASAMetricAtmosphere();

% A spatial density field can also depend on horizontal position.
h_g = @(~) [0; 0; 9.81];
h_rho = @(s) exponential.density(aces.environment.altitude(s, h0)) ...
    * (1 + 0.01*sin(s(1)/1000));
choices = {
    'Constant',    aces.environmentModel("Environment", h0=h0)
    'Exponential', aces.environmentModel("Environment", Density=exponential, h0=h0)
    'NASA Glenn',  aces.environmentModel("Environment", Density=nasa, h0=h0)
    'Spatial',     aces.environmentModel("Function", h_g, h_rho)
};

for j = 1:size(choices, 1)
    model = aces.AircraftModel(RigidBody=body, Environment=choices{j,2});
    for s = [1000 1000; 0 0; 0 -1000]
        [g, rho] = model.Environment.output(s);
        h = aces.environment.altitude(s, h0);
        fprintf('%-12s  h = %4g m   g = %s m/s^2   rho = %.5f kg/m^3\n', ...
            choices{j,1}, h, mat2str(g), rho)
    end
end
