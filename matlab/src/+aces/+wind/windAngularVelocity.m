function omega_W = windAngularVelocity(Phi_W)
% Extract local angular velocity from the skew part of a body-frame gradient.
omega_W = aces.so3.vee(Phi_W);
end
