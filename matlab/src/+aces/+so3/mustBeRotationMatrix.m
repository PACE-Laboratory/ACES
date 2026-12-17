function mustBeRotationMatrix(R)
% Require a finite, real 3-by-3 proper orthogonal matrix.
validateattributes(R, {'single','double'}, {'real','finite','size',[3 3]}, ...
    'aces.so3.mustBeRotationMatrix', 'R')
if norm(R.'*R - eye(3,'like',R),'fro') > sqrt(eps(class(R))) || det(R) <= 0
    error('aces:InvalidRotation', 'R must be a proper orthogonal matrix.')
end
end
