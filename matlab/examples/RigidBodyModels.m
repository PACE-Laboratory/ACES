% From matlab/, run addpath('src','examples') and then RigidBodyModels.
% Compare the same eastbound flight in four sets of attitude coordinates.

%% Choose mass, body-axis inertia about the CG and an attitude representation.
m = 2;                 % kg
I = diag([1 2 3]);     % kg m^2
eulerBody = aces.rigidbody.RigidBody(m, I);  % EulerAngles by default
quaternionBody = aces.rigidbody.RigidBody(m, I, Attitude=aces.rigidbody.UnitQuaternion());
matrixBody = aces.rigidbody.RigidBody(m, I, Attitude=aces.rigidbody.RotationMatrix());
rotationVectorBody = aces.rigidbody.RigidBody(m, I, Attitude=aces.rigidbody.RotationVectorAttitude());

%% Specify the initial attitude once, then encode it for each body.
s = [0; 0; -100];         % NED position (m)
Theta = [pi/6; 0; pi/2];  % Banked 30 degrees, heading east (rad)
R_IB = eulerBody.Attitude.toRotationMatrix(Theta);
v = [20; 0; 0];        % Body axes (m/s)
omega = [0.1; 0; 0];   % Body axes (rad/s)
g = [0; 0; 9.81];      % NED gravity (m/s^2)
F = [0; 0; -m*g(3)];   % Body force excluding weight (N)
M = zeros(3,1);        % Moment about the CG (N m)

for selection = {eulerBody, quaternionBody, matrixBody, rotationVectorBody}
    model = aces.AircraftModel(RigidBody=selection{1});
    body = model.RigidBody;
    % Returns Theta, scalar-first q_IB, R_IB(:) or a rotation vector.
    coordinates = body.Attitude.fromRotationMatrix(R_IB);
    x_rb = [s; coordinates; v; omega];
    f_rb = body.dynamics(x_rb, F, M, g);
    s_dot = f_rb(body.Layout.Position);
    fprintf('%-32s  %2d states  east speed = %g m/s  attitude = %s\n', ...
        class(body.Attitude), body.NumStates, s_dot(2), mat2str(coordinates, 4))
end
