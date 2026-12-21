classdef TestMeasurements < matlab.unittest.TestCase
    methods (Test)
        function rigidBodyUsesNativeCoordinates(test)
            bodies = {aces.rigidbody.RigidBody(2, eye(3)), ...
                aces.rigidbody.RigidBody(2, eye(3), Attitude=aces.rigidbody.UnitQuaternion()), ...
                struct('NumStates', 17)};
            for k = 1:numel(bodies)
                model = aces.AircraftModel(RigidBody=bodies{k}, Measurement="RigidBody", ...
                    Actuator=aces.actuatorModel("FirstOrder", 0.5));
                x = single((1:model.NumStates).');
                states = aces.stateComponents(model, x);
                args = {states.Measurement, x, 0};
                test.verifyEmpty(model.Layout.Measurement)
                test.verifyEqual(model.Measurement.output(args{:}), states.RigidBody)
                test.verifyEqual(model.Measurement.drift(args{:}), zeros(0,1,'single'))
                test.verifyEqual(model.Measurement.diffusion(args{:}), zeros(0,0,'single'))
            end
        end

        function idealIncludesStateAndExogenousOutputs(test)
            body = aces.rigidbody.RigidBody(2, eye(3));
            n_x = body.NumStates + 1;
            y_res = (1:6).';
            exogenous = @(~, x, t) [t; -2; 0; 0; 0; 0.5; x(end)*y_res];
            model = aces.AircraftModel(RigidBody=body, Actuator=aces.actuatorModel("FirstOrder", 1), ...
                Measurement=aces.measurementModel("Ideal", n_x, exogenous), ...
                Estimator=aces.estimatorModel("Identity", n_x + 12));
            x = zeros(model.NumStates, 1);
            x(model.Layout.Actuator) = 2;
            states = aces.stateComponents(model, x);
            y_meas = model.Measurement.output(states.Measurement, x, 3);
            xhat = model.Estimator.output(states.Estimator, y_meas, 3);
            test.verifyEqual(xhat, [x; 3; -2; 0; 0; 0; 0.5; 2*y_res])
        end

        function coloredErrorFeedsEstimator(test)
            body = aces.rigidbody.RigidBody(2, eye(3));
            rates = body.Layout.AngularVelocity(1:2);
            nominal = @(~, x, ~) x(rates);
            sensor = aces.measurementModel("OrnsteinUhlenbeck", 0.5, [0; 0.25], nominal);
            est = aces.estimatorModel(1, 2, 2, ...
                @(x_est, y_meas, ~) sum(y_meas) - x_est, @(x_est, y_meas, ~) [x_est; y_meas(2)]);
            model = aces.AircraftModel(RigidBody=body, Measurement=sensor, Estimator=est);
            test.verifyEqual(model.Layout.Measurement, model.NumStates-1:model.NumStates)
            test.verifyEqual(sensor.NumNoiseInputs, 1)
            x = zeros(model.NumStates, 1);
            x(rates) = [2; 3];
            x(model.Layout.Estimator) = 1;
            x(model.Layout.Measurement) = [0; 0.5];
            states = aces.stateComponents(model, x);
            x_meas = states.Measurement;
            test.verifyEqual(sensor.drift(x_meas, x, 0), [0; -1])
            test.verifyEqual(sensor.diffusion(x_meas, x, 0), [0; 0.5])
            y_meas = sensor.output(x_meas, x, 0);
            test.verifyEqual(y_meas, [2; 3.5])
            test.verifyEqual(sensor.output(x_meas, x, 0), y_meas)
            test.verifyEqual(est.dynamics(states.Estimator, y_meas, 0), 4.5)
            test.verifyEqual(est.output(states.Estimator, y_meas, 0), [1; 3.5])
        end

        function generalMapsReceiveBothStateColumnsAndTime(test)
            f_meas = @(x_meas, x, t) [x(1) - x_meas(1); t*x_meas(2)];
            sigma_meas = @(x_meas, x, t) [x_meas(2); x(1) + t];
            h_meas = @(x_meas, x, t) [x(1); x_meas(1) + t; x_meas(2)];
            sensor = aces.measurementModel(2, 1, 3, f_meas, sigma_meas, h_meas);
            x_meas = [4; -2];
            x = [7; zeros(11,1); x_meas];
            test.verifyEqual(sensor.drift(x_meas, x, 3), [3; -6])
            test.verifyEqual(sensor.diffusion(x_meas, x, 3), [-2; 10])
            test.verifyEqual(sensor.output(x_meas, x, 3), [7; 7; -2])
        end

        function incompatibleDimensions(test)
            sensor = aces.measurementModel(@aces.measurement.OrnsteinUhlenbeckMeasurement, ...
                1, eye(2), @(~, ~, ~) [1 2]);
            id = 'MATLAB:aces:measurement:MeasurementModel:incorrectSize';
            test.verifyError(@() sensor.output([0; 0], zeros(14,1), 0), id)
            test.verifyError(@() sensor.drift(0, zeros(14,1), 0), id)
            bad = aces.measurementModel(2, 1, 1, @(~,~,~) 0, @(~,~,~) [1 2], @(~,~,~) 1);
            test.verifyError(@() bad.diffusion([0; 0], zeros(14,1), 0), ...
                'MATLAB:aces:measurement:FunctionMeasurement:incorrectSize')
        end
    end
end
