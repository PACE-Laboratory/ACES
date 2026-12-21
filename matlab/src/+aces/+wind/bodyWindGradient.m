function Phi_W = bodyWindGradient(grad_W, R_IB)
% Transform a 3-by-3 NED wind Jacobian grad_W (1/s) to body axes.
% R_IB is the 3-by-3 body-to-NED rotation. Both inputs are finite real
% single or double matrices. Phi_W is the full 3-by-3 body Jacobian.
attrs = {'real','finite','size',[3 3]};
validateattributes(grad_W, {'single','double'}, attrs, 'aces.wind.bodyWindGradient', 'grad_W')
validateattributes(R_IB, {'single','double'}, attrs, 'aces.wind.bodyWindGradient', 'R_IB')
Phi_W = R_IB.' * grad_W * R_IB;
end
