function [v_r, omega_r] = windTriangle(x_rb, w_gen, options)
% Return 3-by-1 body-axis air-relative velocity (m/s) and angular rate (rad/s).
% x_rb is the rigid-body column [s; attitude coordinates; v; omega].
% w_gen is the 6-by-1 [NED wind; apparent body angular wind] from output.
% Use finite real single or double columns. Set Attitude=body.Attitude to
% select the attitude coordinates in x_rb. The default is Euler angles.

arguments
    x_rb
    w_gen
    options.Attitude (1,1) aces.rigidbody.AttitudeRepresentation = aces.rigidbody.EulerAngles()
end
validateattributes(w_gen, {'single','double'}, {'real','finite','size',[6 1]}, ...
    'aces.wind.windTriangle', 'w_gen')

R_IB = options.Attitude.rotationMatrix(x_rb);
v = x_rb(end-5:end-3);
omega = x_rb(end-2:end);

% Generalized wind triangle
v_r = v - R_IB.' * w_gen(1:3);
omega_r = omega - w_gen(4:6);
end
