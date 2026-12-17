function [v_r, omega_r] = windTriangle(x_rb, w_gen)
% Return body-frame air-relative translational and angular velocities.
% Only the translational part of the six-row wind column is in inertial axes.
v_r = x_rb.v - x_rb.R_IB.' * w_gen(1:3);
omega_r = x_rb.omega - w_gen(4:6);
end
