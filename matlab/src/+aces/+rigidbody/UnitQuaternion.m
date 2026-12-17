classdef UnitQuaternion < aces.rigidbody.AttitudeRepresentation
    % Scalar-first unit quaternion [q0; q1; q2; q3] for a body-to-NED rotation.

    properties (SetAccess=immutable)
        NumCoordinates = 4
    end

    methods
        function R_IB = toRotationMatrix(~, q_IB)
            % Normalize a local copy so that scale and sign leave the rotation unchanged.
            checkQuaternion(q_IB)
            q = q_IB / max(abs(q_IB));
            q = q / norm(q);
            q0 = q(1);
            u = q(2:4);
            R_IB = (q0^2 - u.'*u)*eye(3,'like',q) + 2*(u*u.' + q0*aces.so3.hat(u));
        end

        function q_IB = fromRotationMatrix(~, R_IB)
            % Recover a unit quaternion with nonnegative scalar component.
            aces.so3.mustBeRotationMatrix(R_IB)

            % Each column of Q = 4*q*q.' is proportional to q. Use the largest
            % diagonal entry so recovery stays well conditioned at half-turns.
            t = trace(R_IB);
            d = 2*aces.so3.vee(R_IB);
            Q = [1+t, d.'; d, R_IB + R_IB.' + (1-t)*eye(3,'like',R_IB)];
            [~, k] = max(diag(Q));
            q_IB = Q(:,k) / norm(Q(:,k));
            % At q0 = 0 the first largest-magnitude component is already positive.
            if q_IB(1) < 0
                q_IB = -q_IB;
            end
        end

        function A = rateMatrix(~, q_IB)
            % Apply Xi/2 to body angular velocity using the signed solver state.
            checkQuaternion(q_IB)
            u = q_IB(2:4);
            Xi = [-u.'; q_IB(1)*eye(3,'like',q_IB) + aces.so3.hat(u)];
            A = Xi / 2;
        end
    end
end

function checkQuaternion(q_IB)
validateattributes(q_IB, {'single','double'}, {'real','finite','size',[4 1]}, ...
    'aces.rigidbody.UnitQuaternion', 'q_IB')
if ~any(q_IB)
    error('aces:ZeroQuaternion', 'A zero quaternion cannot represent an attitude.')
end
end
