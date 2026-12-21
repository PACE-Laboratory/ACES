classdef RotationVectorAttitude < aces.rigidbody.AttitudeRepresentation
    % Local body-to-NED rotation vector phi in radians (3-by-1).
    % The inverse Jacobian is singular at nonzero multiples of 2*pi.

    properties (SetAccess=immutable)
        NumCoordinates = 3
    end

    methods
        function R_IB = toRotationMatrix(~, phi)
            % Map body components to NED with the SO(3) exponential.
            R_IB = aces.so3.exp(phi);
        end

        function phi = fromRotationMatrix(~, R_IB)
            % Return the principal rotation vector with norm at most pi.
            phi = aces.so3.log(R_IB);
        end

        function A = rateMatrix(~, phi)
            % Map body-axis angular velocity to rotation-vector rates.
            A = aces.so3.rightJacobianInverse(phi);
        end
    end
end
