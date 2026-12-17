function Jinv = leftJacobianInverse(phi)
% Map angular velocity in the fixed frame to rotation-vector rates.
Jinv = aces.so3.rightJacobianInverse(phi).';
end
