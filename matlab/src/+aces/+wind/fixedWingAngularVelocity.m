function omega_w = fixedWingAngularVelocity(Phi_W)
% Return the fixed-wing apparent angular velocity from a body-frame gradient.
omega_w = [Phi_W(3,2); -Phi_W(3,1); Phi_W(2,1)];
end
