function R = exp(phi)
% Return the active rotation for a 3-by-1 rotation vector in radians.
Phi = aces.so3.hat(phi);
theta = norm(phi);
I = eye(3,'like',phi);
if theta == 0
    R = I;
    return
end

% Rodrigues' formula with a half-angle expression for 1 - cos(theta).
K = Phi / theta;
R = I + sin(theta)*K + 2*sin(theta/2)^2*(K*K);
end
