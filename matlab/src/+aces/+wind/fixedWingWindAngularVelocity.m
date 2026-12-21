function omega_w = fixedWingWindAngularVelocity(Phi_W)
% Map the 3-by-3 body wind Jacobian Phi_W (1/s, finite real single or
% double) to the 3-by-1 fixed-wing apparent angular velocity (rad/s).
validateattributes(Phi_W, {'single','double'}, {'real','finite','size',[3 3]}, ...
    'aces.wind.fixedWingWindAngularVelocity', 'Phi_W')
omega_w = [Phi_W(3,2); -Phi_W(3,1); Phi_W(2,1)];
end
