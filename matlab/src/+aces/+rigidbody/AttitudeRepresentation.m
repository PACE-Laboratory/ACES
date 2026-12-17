classdef (Abstract) AttitudeRepresentation
    % Abstract SO(3) parameterization

    properties (Abstract, SetAccess=immutable)
        NumCoordinates
    end

    methods (Abstract)
        R_IB = toRotationMatrix(obj, coordinates)
        coordinates = fromRotationMatrix(obj, R_IB)
        A = rateMatrix(obj, coordinates)
    end

    methods
        function converted = convertTo(source, target, coordinates)
            % Express the same body-to-NED rotation in the target coordinates.
            arguments
                source (1,1) aces.rigidbody.AttitudeRepresentation
                target (1,1) aces.rigidbody.AttitudeRepresentation
                coordinates
            end
            converted = target.fromRotationMatrix(source.toRotationMatrix(coordinates));
        end

        function rates = kinematics(obj, coordinates, omega)
            % Return coordinate rates for a body-frame angular velocity.
            validateattributes(omega, {'single','double'}, {'real','size',[3 1]}, ...
                'aces.rigidbody.AttitudeRepresentation.kinematics', 'omega')
            rates = obj.rateMatrix(coordinates)*omega;
        end
    end
end
