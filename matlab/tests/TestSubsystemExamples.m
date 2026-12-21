classdef TestSubsystemExamples < matlab.unittest.TestCase
    properties (TestParameter)
        example = {'RigidBodyModels', 'EnvironmentModels', 'windModels', ...
            'ActuatorModels', 'MeasurementModels', 'EstimatorModels', 'ControllerModels'}
    end

    methods (TestClassSetup)
        function includeExamples(test)
            examples = fullfile(fileparts(mfilename('fullpath')), '..', 'examples');
            test.applyFixture(matlab.unittest.fixtures.PathFixture(examples));
        end
    end

    methods (Test)
        function runsIndependently(~, example)
            run(example)
        end

        function rejectUnknownBuiltIn(test)
            test.verifyError(@() aces.actuatorModel("ConstantWind"), ...
                'aces:UnknownModel')
        end

        function rejectWrongSubclass(test)
            id = 'aces:InvalidSubsystem';
            test.verifyError(@() aces.environmentModel(@aces.environment.UniformGravity), id)
            test.verifyError(@() aces.actuatorModel(@DecayingGust, 4), id)
            test.verifyError(@() aces.measurementModel(@aces.estimation.IdentityEstimator, 1), id)
            test.verifyError(@() aces.estimatorModel(@aces.actuator.DirectActuator, 1), id)
            test.verifyError(@() aces.controllerModel(@RateLimitedActuator, 0.5, 1), id)
            test.verifyError(@() aces.windModel(@aces.actuator.DirectActuator, 1), id)
        end

        function commandLimitPreservesDynamics(test)
            ctrl = aces.control.LinearOutputFeedback(0, -1, 1, 0, 0, 0);
            limited = aces.controllerModel(@CommandLimiter, ctrl, 0.5);
            test.verifyEqual(limited.output(-2, 1, 0), -0.5)
            test.verifyEqual(limited.output(0.25, 1, 0), 0.25)
            test.verifyEqual(limited.dynamics(-2, 1, 0), -1)
        end
    end
end
