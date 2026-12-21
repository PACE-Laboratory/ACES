% From matlab/, run addpath('src','examples') and then windModels.
% Compare vertical winds at the origin during level northward flight.
body = aces.rigidbody.RigidBody(2, diag([1 2 3]));

%% Prescribe a constant wind or a field and its spatial gradient.
steady = aces.windModel("Constant", [0; 0; 2]);
k = 2*pi/40;  % One period per 40 m north
W = @(s, ~) [0; 0; 2 + sin(k*s(1))];
grad_W = @(s, ~) [0 0 0; 0 0 0; k*cos(k*s(1)) 0 0];
field = aces.windModel("WindField", W, grad_W, Attitude=body.Attitude);
% Replace the default fixed-wing angular wind by the local flow rotation.
rotation = aces.windModel("WindField", W, grad_W, @aces.wind.windAngularVelocity, ...
    Attitude=body.Attitude);

%% Supply samples instead. See compareWindFields for a graphical comparison.
north = 0:5:35;  % Omit the repeated endpoint of the periodic field.
east = -1:1;
down = -1:1;
[N,~,~] = ndgrid(north, east, down);
values = cat(4, zeros(size(N)), zeros(size(N)), 2 + sin(k*N));
sampled = aces.windModel("WindGrid", north, east, down, values, Attitude=body.Attitude);
periodic = aces.windModel("FourierWind", north, east, down, values, ...
    Modes=[1 0 0], Attitude=body.Attitude);

% For a changing field, insert a time dimension before the three components.
times = [0 2];  % s
[N,~,~,T] = ndgrid(north, east, down, times);
snapshots = cat(5, zeros(size(N)), zeros(size(N)), 2 + (1+T).*sin(k*N));
changing = aces.windModel("WindGrid", north, east, down, snapshots, ...
    Time=times, Attitude=body.Attitude);

%% Give a vertical gust a four-second decay time.
% The shaping filter uses the first of six Wiener inputs. The function
% handles and DecayingGust describe the same decay without forcing.
shaping = aces.windModel("ShapingFilterWind", -1/4, [1 0 0 0 0 0], ...
    [0; 0; 1], zeros(3,1), Attitude=body.Attitude);
f_w = @(x_w, ~, ~, tau) -x_w / tau;
sigma_w = @(~, ~, ~, ~) zeros(1,0);
h_w = @(x_w, ~, ~, ~) [0; 0; x_w; 0; 0; 0];
byFunction = aces.windModel(1, 0, f_w, sigma_w, h_w, 4);
custom = aces.windModel(@DecayingGust, 4);

%% All winds give 2 m/s down here. Compare pitch rate, drift and diffusion.
t = 1;  % Halfway between the two snapshots
choices = {
    'Constant',         steady
    'Fixed wing',       field
    'Flow rotation',    rotation
    'Frozen grid',      sampled
    'Fourier',          periodic
    'Changing grid',    changing
    'Shaping filter',   shaping
    'Function handles', byFunction
    'DecayingGust',     custom
};
for j = 1:size(choices, 1)
    model = aces.AircraftModel(RigidBody=body, Wind=choices{j,2});
    x = zeros(model.NumStates, 1);
    x(model.Layout.RigidBody) = [zeros(6,1); 20; 0; 0; zeros(3,1)];
    x(model.Layout.Wind) = 2;
    states = aces.stateComponents(model, x);
    x_rb = states.RigidBody;
    x_w = states.Wind;
    w_gen = model.Wind.output(x_w, x_rb, t);
    [v_r, omega_r] = aces.wind.windTriangle(x_rb, w_gen, Attitude=model.RigidBody.Attitude);
    fprintf('%-16s  v_r = %s  omega_r = %-14s  f_w = %-10s  sigma_w = %s\n', ...
        choices{j,1}, mat2str(v_r), mat2str(omega_r, 4), ...
        mat2str(model.Wind.drift(x_w, x_rb, t)), mat2str(model.Wind.diffusion(x_w, x_rb, t)))
end
