function Phi_W = bodyWindGradient(grad_W, R_IB)
% Transform a 3-by-3 inertial wind gradient into the body frame.
Phi_W = R_IB.' * grad_W * R_IB;
end
