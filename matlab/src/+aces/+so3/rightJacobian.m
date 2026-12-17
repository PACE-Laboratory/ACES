function J = rightJacobian(phi)
% Map rotation-vector rates to angular velocity in the rotating frame.
Phi = aces.so3.hat(phi);
theta = norm(phi);
I = eye(3,'like',phi);
if theta < eps(class(phi))^(1/4)
    % Keep terms through third order when theta^4 is below machine precision.
    J = I - (1/2 - theta^2/24)*Phi + (Phi*Phi)/6;
else
    K = Phi / theta;
    J = I - (2*sin(theta/2)^2/theta)*K + (1 - sin(theta)/theta)*(K*K);
end
end
