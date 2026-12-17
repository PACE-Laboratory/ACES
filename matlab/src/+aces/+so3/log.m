function phi = log(R)
% Return a principal rotation vector with magnitude in [0, pi] radians.
aces.so3.mustBeRotationMatrix(R)
v = aces.so3.vee(R);

% v = sin(theta)*axis. atan2 resolves small angles even when the trace rounds to 3.
s = norm(v);
c = (trace(R) - 1)/2;
theta = atan2(s,c);
if c < 0
    % Near pi the skew part vanishes. Recover the axis from the largest
    % column of (R + R.')/2 - c*I = (1 - c)*axis*axis.'.
    [~, k] = max(diag(R));
    axis = (R(:,k) + R(k,:).')/2;
    axis(k) = axis(k) - c;
    if s > 4*eps(class(R)) && axis.'*v < 0
        axis = -axis;
    end
    phi = (theta/norm(axis))*axis;
elseif s == 0
    phi = zeros(3,1,'like',R);
else
    phi = (theta/s)*v;
end
end
