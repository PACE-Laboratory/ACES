function h = altitude(s, h0)
% Altitude above mean sea level (m) from the 3-by-1 NED position s (m).
% The NED origin is at altitude h0 (m), defaulting to sea level.
arguments
    s
    h0 (1,1) {mustBeFloat,mustBeReal,mustBeFinite} = 0
end
validateattributes(s, {'single','double'}, {'real','finite','size',[3 1]}, ...
    'aces.environment.altitude', 's')
h = h0 - s(3);
end
