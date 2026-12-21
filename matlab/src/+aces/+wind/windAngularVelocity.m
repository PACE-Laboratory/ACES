function omega_W = windAngularVelocity(Phi_W)
% Extract local body-axis rotation (3-by-1, rad/s) from the skew part
% of the 3-by-3 body wind Jacobian Phi_W (1/s, finite real single or double).
omega_W = aces.so3.vee(Phi_W);
end
