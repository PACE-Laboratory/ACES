classdef EulerAngles < aces.rigidbody.AttitudeRepresentation
    % Roll, pitch and yaw in radians for the ACES 1-2-3 Euler sequence.

    properties (SetAccess=immutable)
        NumCoordinates = 3
    end

    methods
        function R_IB = toRotationMatrix(~, Theta)
            % Map body components to North-East-Down using [roll; pitch; yaw] in radians.
            validateattributes(Theta, {'single','double'}, {'real','size',[3 1]}, ...
                'aces.rigidbody.EulerAngles.toRotationMatrix', 'Theta')
            sPhi = sin(Theta(1));
            cPhi = cos(Theta(1));
            sTheta = sin(Theta(2));
            cTheta = cos(Theta(2));
            sPsi = sin(Theta(3));
            cPsi = cos(Theta(3));

            % R3(yaw) R2(pitch) R1(roll)
            R_IB = [cPsi*cTheta, cPsi*sTheta*sPhi - sPsi*cPhi, cPsi*sTheta*cPhi + sPsi*sPhi;
                    sPsi*cTheta, sPsi*sTheta*sPhi + cPsi*cPhi, sPsi*sTheta*cPhi - cPsi*sPhi;
                    -sTheta,     cTheta*sPhi,                  cTheta*cPhi];
        end

        function Theta = fromRotationMatrix(~, R_IB)
            % Recover principal [roll; pitch; yaw] in radians from a body-to-NED rotation.
            % At gimbal lock choose zero yaw and absorb the remaining rotation into roll.
            aces.so3.mustBeRotationMatrix(R_IB)
            cTheta = hypot(R_IB(1,1), R_IB(2,1));
            pitch = atan2(-R_IB(3,1), cTheta);
            if cTheta > 8*eps(class(R_IB))
                yaw = atan2(R_IB(2,1), R_IB(1,1));
            else
                yaw = zeros(1,'like',R_IB);
            end

            % Remove yaw first so that the two entries used for roll stay well scaled.
            sPsi = sin(yaw);
            cPsi = cos(yaw);
            roll = atan2(sPsi*R_IB(1,3) - cPsi*R_IB(2,3), cPsi*R_IB(2,2) - sPsi*R_IB(1,2));
            Theta = [roll; pitch; yaw];
        end

        function L_IB = rateMatrix(~, Theta)
            % Map body angular velocity to [roll; pitch; yaw] rates away from gimbal lock.
            validateattributes(Theta, {'single','double'}, {'real','size',[3 1]}, ...
                'aces.rigidbody.EulerAngles.rateMatrix', 'Theta')
            cTheta = cos(Theta(2));
            if abs(cTheta) <= sqrt(eps(class(Theta)))
                error('aces:SingularEulerRates', 'Euler angle rates are singular at this pitch.')
            end
            sPhi = sin(Theta(1));
            cPhi = cos(Theta(1));
            tTheta = tan(Theta(2));
            L_IB = [1, sPhi*tTheta, cPhi*tTheta;
                    0, cPhi,       -sPhi;
                    0, sPhi/cTheta, cPhi/cTheta];
        end
    end
end
