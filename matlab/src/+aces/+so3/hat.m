function S = hat(a)
% Return the skew-symmetric matrix satisfying S*b = cross(a,b).
validateattributes(a, {'single','double'}, {'real','finite','size',[3 1]}, 'aces.so3.hat', 'a')
S = [    0, -a(3),  a(2);
      a(3),     0, -a(1);
     -a(2),  a(1),     0];
end
