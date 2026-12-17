function Jinv = rightJacobianInverse(phi)
% Map angular velocity in the rotating frame to rotation-vector rates.
Phi = aces.so3.hat(phi);
theta = norm(phi);
I = eye(3,'like',phi);
if theta < eps(class(phi))^(1/4)
    Jinv = I + Phi/2 + (Phi*Phi)/12;
else
    % The half-angle form is regular at pi and singular at nonzero full turns.
    h = theta/2;
    s = sin(h);
    if abs(s) <= eps(theta)
        error('aces:SingularJacobian', ...
            'The rotation Jacobian is singular at nonzero multiples of 2*pi.')
    end
    K = Phi / theta;
    Jinv = I + Phi/2 + (1 - h*cos(h)/s)*(K*K);
end
end
