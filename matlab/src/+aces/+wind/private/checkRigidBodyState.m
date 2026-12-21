function checkRigidBodyState(x_rb)
% Maps that do not decode attitude still require the rigid-body state column.
validateattributes(x_rb, {'single','double'}, {'real','finite','column','nonempty'}, ...
    'aces.wind.WindModel', 'x_rb')
end
