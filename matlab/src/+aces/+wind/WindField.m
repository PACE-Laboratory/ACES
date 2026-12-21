classdef WindField < aces.wind.WindModel
    % Prescribed, possibly time-varying wind with no states or noise inputs.
    % `WindField(W, grad_W, gradientToAngular)` takes scalar function handles.
    % W(s,t) returns 3-by-1 NED wind (m/s) at NED position s (3-by-1, m)
    % and scalar time t (s). grad_W(s,t) returns its 3-by-3 spatial Jacobian
    % (1/s), with velocity components in rows and position coordinates in columns.
    % The optional gradientToAngular(Phi_W,t) maps the 3-by-3 body-frame gradient
    % to 3-by-1 apparent body rates (rad/s). A function of Phi_W alone is
    % also accepted, including the default fixedWingWindAngularVelocity.
    % Use finite real single or double arrays for callback inputs and results.
    % Set Attitude=body.Attitude to interpret x_rb in the body's coordinates.
    % The default is aces.rigidbody.EulerAngles().
    % Use WindField.WindGrid or WindField.FourierWind for sampled fields.

    properties (SetAccess=immutable)
        Attitude
        W
        grad_W
        GradientToAngular
    end

    methods
        function obj = WindField(W, grad_W, gradientToAngular, options)
            arguments
                W (1,1) function_handle
                grad_W (1,1) function_handle
                gradientToAngular (1,1) function_handle = @aces.wind.fixedWingWindAngularVelocity
                options.Attitude (1,1) aces.rigidbody.AttitudeRepresentation = aces.rigidbody.EulerAngles()
            end
            obj@aces.wind.WindModel(0,0);
            obj.Attitude = options.Attitude;
            obj.W = W;
            obj.grad_W = grad_W;
            if nargin(gradientToAngular) == 1
                obj.GradientToAngular = @(Phi_W,~) gradientToAngular(Phi_W);
            else
                obj.GradientToAngular = gradientToAngular;
            end
        end

        function f_w = drift(~, x_w, x_rb, ~)
            % Return the empty state column.
            checkRigidBodyState(x_rb)
            f_w = zeros(0,1,'like',x_w);
        end

        function sigma_w = diffusion(~, ~, x_rb, ~)
            % There are no states or noise inputs.
            checkRigidBodyState(x_rb)
            sigma_w = zeros(0,0);
        end

        function w_gen = output(obj, ~, x_rb, t)
            % Evaluate the inertial wind and map its body-frame gradient to angular wind.
            R_IB = obj.Attitude.rotationMatrix(x_rb);
            s = x_rb(1:3);
            w = obj.W(s, t);
            validateattributes(w, {'single','double'}, {'real','finite','size',[3 1]}, ...
                'aces.wind.WindField', 'W(s,t)')
            Phi_W = aces.wind.bodyWindGradient(obj.grad_W(s, t), R_IB);
            omega_w = obj.GradientToAngular(Phi_W, t);
            validateattributes(omega_w, {'single','double'}, {'real','finite','size',[3 1]}, ...
                'aces.wind.WindField', 'omega_w')
            w_gen = [w; omega_w];
        end
    end

    methods (Static)
        function obj = WindGrid(north, east, down, values, gradientToAngular, options)
            % Interpolate sampled NED velocities and their spatial differences.
            % Supply increasing grid vectors in m and an N-by-E-by-D-by-3
            % array in m/s, in ndgrid order. For time-varying data, supply
            % Time=times (s) and N-by-E-by-D-by-T-by-3 values.
            % Linear interpolation is confined to the sampled domain.
            arguments
                north
                east
                down
                values
                gradientToAngular (1,1) function_handle = @aces.wind.fixedWingWindAngularVelocity
                options.Time = []
                options.Attitude (1,1) aces.rigidbody.AttitudeRepresentation = aces.rigidbody.EulerAngles()
            end
            grid = sampleGrid(north, east, down, options.Time, values);
            % Each volume holds one velocity component at one time. MATLAB
            % gradient returns the column (east) derivative before north.
            count = 3 * max(1, numel(options.Time));
            derivatives = zeros([size(values,1:3) count 3], 'like', values);
            for k = 1:count
                [dEast, dNorth, dDown] = gradient(values(:,:,:,k), east, north, down);
                derivatives(:,:,:,k,1) = dNorth;
                derivatives(:,:,:,k,2) = dEast;
                derivatives(:,:,:,k,3) = dDown;
            end
            velocity = griddedInterpolant(grid, values, 'linear', 'none');
            jacobian = griddedInterpolant(grid, reshape(derivatives, [size(values) 3]), 'linear', 'none');
            if isempty(options.Time)
                point = @(s,~) s.';
            else
                point = @(s,t) [s; t].';
            end
            W = @(s,t) reshape(velocity(point(s,t)), 3, 1);
            grad_W = @(s,t) reshape(jacobian(point(s,t)), 3, 3);
            obj = aces.wind.WindField(W, grad_W, gradientToAngular, Attitude=options.Attitude);
        end

        function obj = FourierWind(north, east, down, values, gradientToAngular, options)
            % Fit a frozen periodic field with an analytical spatial Jacobian.
            % Use the spatial WindGrid layout with uniform spacing on each
            % axis. Sample one period per axis, omitting the repeated endpoint.
            % Modes=[mN mE mD] retains the first m nonzero harmonics on each
            % axis, up to floor(n/2) for n samples (default). Zero removes
            % variation along that axis. The mean is always retained.
            % Both callbacks accept time and ignore it.
            arguments
                north
                east
                down
                values
                gradientToAngular (1,1) function_handle = @aces.wind.fixedWingWindAngularVelocity
                options.Modes = floor(size(values,1:3)/2)
                options.Attitude (1,1) aces.rigidbody.AttitudeRepresentation = aces.rigidbody.EulerAngles()
            end
            grid = sampleGrid(north, east, down, [], values);
            validateattributes(options.Modes, {'numeric'}, ...
                {'vector','numel',3,'real','finite','integer','nonnegative'}, ...
                'aces.wind.WindField.FourierWind', 'Modes')
            if any(options.Modes(:).' > floor(size(values,1:3)/2))
                error('aces:TooManyWindModes', 'Each mode count must be at most half the sample count on its axis.')
            end
            origin = [north(1); east(1); down(1)];
            waveNumbers = cell(1,3);
            coefficients = values;
            for j = 1:3
                axis = grid{j};
                n = numel(axis);
                step = (axis(end) - axis(1)) / (n-1);
                if any(abs(diff(axis) - step) > 8*eps(max(abs(axis))))
                    error('aces:NonuniformWindGrid', 'FourierWind requires equally spaced samples on each axis.')
                end
                modes = ifftshift(-floor(n/2):ceil(n/2)-1);
                coefficients = fft(coefficients, [], j) ./ n;
                % Keep both signs of each harmonic and the original period.
                if options.Modes(j) < floor(n/2)
                    keep = abs(modes) <= options.Modes(j);
                    indices = {':', ':', ':', ':'};
                    indices{j} = keep;
                    coefficients = coefficients(indices{:});
                    modes = modes(keep);
                end
                waveNumbers{j} = (2*pi/(n*step)) * modes;
            end
            W = @(s,~) evaluateFourier(coefficients, waveNumbers, s-origin, false);
            grad_W = @(s,~) evaluateFourier(coefficients, waveNumbers, s-origin, true);
            obj = aces.wind.WindField(W, grad_W, gradientToAngular, Attitude=options.Attitude);
        end
    end
end

function grid = sampleGrid(north, east, down, times, values)
grid = {north, east, down};
if ~isempty(times)
    grid{4} = times;
end
for k = 1:numel(grid)
    validateattributes(grid{k}, {'single','double'}, {'real','finite','vector'})
    if numel(grid{k}) < 2 || any(diff(grid{k}) <= 0)
        error('aces:InvalidWindGrid', 'Each grid axis needs at least two strictly increasing coordinates.')
    end
end
if ~isempty(times) && times(1) < 0
    error('aces:InvalidWindGrid', 'Snapshot times must be nonnegative.')
end
validateattributes(values, {'single','double'}, {'real','finite','size',[cellfun(@numel, grid) 3]}, ...
    'aces.wind.WindField', 'values')
end

function result = evaluateFourier(coefficients, waveNumbers, offset, withGradient)
[N, dN] = fourierBasis(waveNumbers{1}, offset(1));
[E, dE] = fourierBasis(waveNumbers{2}, offset(2));
[D, dD] = fourierBasis(waveNumbers{3}, offset(3));
if withGradient
    result = [series(coefficients, dN, E, D), ...
              series(coefficients, N, dE, D), ...
              series(coefficients, N, E, dD)];
else
    result = series(coefficients, N, E, D);
end
end

function [basis, derivative] = fourierBasis(k, distance)
basis = exp(1i*k*distance);
derivative = 1i*k .* basis;
% The retained count is even only when it includes the Nyquist cosine.
n = numel(k);
if mod(n,2) == 0
    basis(n/2+1) = real(basis(n/2+1));
    derivative(n/2+1) = real(derivative(n/2+1));
end
end

function w = series(coefficients, N, E, D)
% Sum one spatial dimension at a time, leaving the three NED components.
eastDown = N * reshape(coefficients, numel(N), []);
down = E * reshape(eastDown, numel(E), []);
w = real(D * reshape(down, numel(D), 3)).';
end
