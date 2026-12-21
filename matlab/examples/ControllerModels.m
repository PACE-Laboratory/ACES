% From matlab/, run addpath('src','examples') and then ControllerModels.
% Compare proportional feedback, integral action and a limited command.
close all
clear
clc
addpath(genpath('../src'))

%% Specify proportional feedback with a gain or two three-input handles.
xhat = [18; 0; 0];  % Estimated velocity in body axes (m/s)
x_ref = [20; 0; 0];
u_ref = 0;
K = [0.25 0 0];
proportional = aces.controllerModel("LinearStateFeedback", K, u_ref, x_ref);
byFunction = aces.controllerModel(0, 1, ...
    @(x_ctrl, ~, ~) x_ctrl, @(~, xhat, ~) u_ref - K*(xhat - x_ref));

%% Integrate the forward velocity error using all of xhat or a selector.
fullFeedback = aces.controllerModel("LinearOutputFeedback", 0, [-1 0 0], 0.125, -K, u_ref, x_ref);
forward = @(xhat, ~) xhat(1);
y_ref = forward(x_ref, 0);
withIntegral = aces.controllerModel("LinearOutputFeedback", 0, -1, 0.125, -0.25, u_ref, y_ref, forward);

%% Implement the limited law with handles or wrap the linear controller.
% Passing fixed parameters adds a fourth argument to both handles.
p = struct('target', y_ref, 'limit', 0.625);
f_ctrl = @(~, xhat, ~, p) p.target - xhat(1);
h_ctrl = @(x_ctrl, xhat, ~, p) max(-p.limit, ...
    min(p.limit, 0.125*x_ctrl + 0.25*(p.target - xhat(1))));
limited = aces.controllerModel(1, 1, f_ctrl, h_ctrl, p);
custom = aces.controllerModel(@CommandLimiter, withIntegral, p.limit);

%% Only the dynamic controllers have an integral state.
body = aces.rigidbody.RigidBody(2, eye(3));
t = 0;
choices = {
    'Proportional gain',    proportional
    'Static handles',       byFunction
    'Full feedback',        fullFeedback
    'Selected feedback',    withIntegral
    'Dynamic handles',      limited
    'CommandLimiter',       custom
};
for j = 1:size(choices, 1)
    model = aces.AircraftModel(RigidBody=body, Controller=choices{j,2});
    x = zeros(model.NumStates, 1);
    x(model.Layout.Controller) = 2;
    states = aces.stateComponents(model, x);
    x_ctrl = states.Controller;
    u = model.Controller.output(x_ctrl, xhat, t);
    fprintf('%-18s  u = %-6g  f_ctrl = %s\n', choices{j,1}, u, ...
        mat2str(model.Controller.dynamics(x_ctrl, xhat, t)))
end
