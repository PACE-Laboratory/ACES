function a = vee(A)
% Recover the vector corresponding to the skew-symmetric part of a 3-by-3 matrix.
validateattributes(A, {'single','double'}, {'real','finite','size',[3 3]}, 'aces.so3.vee', 'A')
a = [A(3,2) - A(2,3); A(1,3) - A(3,1); A(2,1) - A(1,2)] / 2;
end
