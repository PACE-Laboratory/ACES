classdef TestSO3 < matlab.unittest.TestCase
    methods (Test)
        function hatAndVee(test)
            a = [1; 2; 3];
            b = [4; 5; 6];
            S = aces.so3.hat(a);
            test.verifyEqual(S*b, cross(a,b))
            test.verifyEqual(aces.so3.vee(S), a)
            test.verifyEqual(aces.so3.vee(S + b*b.'), a)
        end

        function exponentialAndPrincipalLog(test)
            axis = [1; 2; -3]/sqrt(14);
            for theta = [0, 1e-12, 0.4, pi/2, pi-1e-8, pi+1e-8, 2*pi]
                phi = theta*axis;
                R = aces.so3.exp(phi);
                test.verifyEqual(R, expm(aces.so3.hat(phi)), 'AbsTol', 5e-15)
                principal = theta - 2*pi*(theta > pi);
                test.verifyEqual(aces.so3.log(R), principal*axis, 'AbsTol', 5e-15)
            end
        end

        function halfTurn(test)
            % Both signs describe this rotation. Resolve the tied components in order.
            R = [0 -1 0; -1 0 0; 0 0 -1];
            phi = aces.so3.log(R);
            test.verifyEqual(phi, (pi/sqrt(2))*[1; -1; 0], 'AbsTol', 1e-15)
            test.verifyEqual(aces.so3.exp(phi), R, 'AbsTol', 1e-15)
        end

        function jacobianFrames(test)
            % Differentiate the matrix exponential independently of the SO(3) maps.
            phi = [0.7; -0.4; 1.3];
            dphi = [0.1; 1; -0.5];
            A = aces.so3.hat(phi);
            R = expm(A);
            h = 1e-5;
            dA = h*aces.so3.hat(dphi);
            Rdot = (expm(A + dA) - expm(A - dA))/(2*h);
            omegaBody = aces.so3.rightJacobian(phi)*dphi;
            omegaFixed = aces.so3.leftJacobian(phi)*dphi;
            test.verifyEqual(aces.so3.hat(omegaBody), R.'*Rdot, 'AbsTol', 1e-10)
            test.verifyEqual(aces.so3.hat(omegaFixed), Rdot*R.', 'AbsTol', 1e-10)
        end

        function limitsAndInverses(test)
            for precision = ["single", "double"]
                I = eye(3,precision);
                tol = 20*eps(precision);
                for theta = [0, 1e-8, 0.01, 0.7, pi, 4.5]
                    phi = cast([0; 0; theta], precision);
                    J = aces.so3.rightJacobian(phi);
                    test.verifyEqual(J*aces.so3.rightJacobianInverse(phi), I, 'AbsTol', tol)
                    test.verifyEqual(aces.so3.leftJacobian(phi)*aces.so3.leftJacobianInverse(phi), ...
                        I, 'AbsTol', tol)
                    R = aces.so3.exp(phi);
                    test.verifyEqual(aces.so3.exp(aces.so3.log(R)), R, 'AbsTol', tol)
                end
            end
        end

        function fullTurnSingularity(test)
            phi = [2*pi; 0; 0];
            test.verifyEqual(aces.so3.rightJacobian(phi), diag([1 0 0]), 'AbsTol', 1e-15)
            test.verifyError(@() aces.so3.rightJacobianInverse(phi), 'aces:SingularJacobian')
            test.verifyError(@() aces.so3.leftJacobianInverse(-phi), 'aces:SingularJacobian')
        end

        function rotationToleranceUsesInputPrecision(test)
            R = diag([1 1 1+1e-6]);
            aces.so3.mustBeRotationMatrix(single(R))
            test.verifyError(@() aces.so3.mustBeRotationMatrix(R), 'aces:InvalidRotation')
        end

        function invalidRotations(test)
            test.verifyError(@() aces.so3.log(diag([1 1 -1])), 'aces:InvalidRotation')
            test.verifyError(@() aces.so3.log(2*eye(3)), 'aces:InvalidRotation')
        end
    end
end
