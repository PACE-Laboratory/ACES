function J = leftJacobian(phi)
% Map rotation-vector rates to angular velocity in the fixed frame.
J = aces.so3.rightJacobian(phi).';
end
