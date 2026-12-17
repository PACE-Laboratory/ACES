classdef RotationMatrix < aces.rigidbody.AttitudeRepresentation
    % Body-to-NED rotation stored column by column as R_IB(:).

    properties (SetAccess=immutable)
        NumCoordinates = 9
    end

    methods
        function R_IB = toRotationMatrix(~, coordinates)
            % Unpack the nine entries without projecting the solver state onto SO(3).
            validateattributes(coordinates, {'single','double'}, {'real','finite','size',[9 1]}, ...
                'aces.rigidbody.RotationMatrix.toRotationMatrix', 'coordinates')
            R_IB = reshape(coordinates, 3, 3);
        end

        function coordinates = fromRotationMatrix(~, R_IB)
            % Stack the columns of a body-to-NED rotation.
            aces.so3.mustBeRotationMatrix(R_IB)
            coordinates = R_IB(:);
        end

        function A = rateMatrix(obj, coordinates)
            % Each three-row block gives one column of R_IB*S(omega).
            R_IB = obj.toRotationMatrix(coordinates);
            r1 = R_IB(:,1);
            r2 = R_IB(:,2);
            r3 = R_IB(:,3);
            z = zeros(3,1,'like',R_IB);
            A = [  z, -r3,  r2;
                  r3,   z, -r1;
                 -r2,  r1,   z];
        end
    end
end
