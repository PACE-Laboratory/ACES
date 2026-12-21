% From matlab/, run addpath('src','examples') and then compareWindFields.
% Compare WindGrid and three FourierWind fits to the same frozen NED field.
close all
clear
clc
addpath(genpath('../src'))

%% Sample one period per axis, without repeating the endpoints.
north = 0:10:150;  % m
east = 0:10:150;
down = 0:5:75;
[N,E,D] = ndgrid(north,east,down);

% Each cutoff below admits one more wave. The shortest wave has a small
% velocity amplitude but contributes substantially to the spatial gradient.
a = 2*pi*(N/160 + E/160 - D/80);
b = 2*pi*(3*N/160 - 2*E/160 + D/80);
c = 2*pi*(6*N/160 + 2*E/160 + 4*D/80);
values = cat(4, 5 + 1.4*sin(a) + 0.6*cos(b) + 0.3*sin(c), ...
               -1 + 0.9*cos(a) - 0.5*sin(b) + 0.2*cos(c), ...
                    0.6*sin(a+0.8) + 0.3*cos(b-0.5) - 0.15*sin(c));

%% Fit each model once. Each row lists the north, east and down limits.
modes = [1 1 1; 3 3 3; 6 6 6];
fields = cell(1, 1+size(modes,1));
labels = strings(size(fields));
fields{1} = aces.windModel("WindGrid", north, east, down, values);
labels(1) = "WindGrid";
for k = 1:size(modes,1)
    fields{k+1} = aces.windModel("FourierWind", north, east, down, values, Modes=modes(k,:));
    labels(k+1) = "FourierWind " + mat2str(modes(k,:));
end

%% Evaluate both callbacks between grid nodes along a northward line.
positions = linspace(north(1), north(end), 601);
eastPosition = 37;
downPosition = 18;
velocities = zeros(3, numel(positions), numel(fields));
gradients = zeros(3, 3, numel(positions), numel(fields));
for k = 1:numel(fields)
    field = fields{k};
    for p = 1:numel(positions)
        s = [positions(p); eastPosition; downPosition];
        velocities(:,p,k) = field.W(s, 0);
        gradients(:,:,p,k) = field.grad_W(s, 0);
    end
end

%% Compare velocities and all nine entries of the spatial Jacobian.
components = ["North" "East" "Down"];
location = sprintf(' at %g m east and %g m down', eastPosition, downPosition);
figure(Name="Wind velocities", Position=[80 80 1000 700]);
layout = tiledlayout(3,1, TileSpacing="compact", Padding="compact");
title(layout, "Wind velocity" + location)
for i = 1:3
    nexttile
    plotProfiles(positions, squeeze(velocities(i,:,:)))
    ylim padded
    ylabel(components(i) + " (m/s)")
end
labelProfiles(layout, labels)

figure(Name="Wind gradients", Position=[120 100 1160 760]);
layout = tiledlayout(3,3, TileSpacing="compact", Padding="compact");
title(layout, "Spatial wind gradients" + location)
for i = 1:3
    % Use the same scale for all three derivatives of one component.
    limit = 1.1*max(abs(gradients(i,:,:,:)), [], 'all');
    for j = 1:3
        nexttile
        plotProfiles(positions, squeeze(gradients(i,j,:,:)))
        ylim([-limit limit])
        if i == 1
            title(components(j) + " derivative")
        end
        if j == 1
            ylabel(components(i) + " wind (1/s)")
        end
    end
end
labelProfiles(layout, labels)

function plotProfiles(positions, profiles)
lines = plot(positions, profiles, LineWidth=1.6);
colororder(gca, ["#26374E" "#4477CC" "#D65B13" "#00866C"])
set(lines(2:3:end), LineStyle="--")
set(lines(3:3:end), LineStyle="-.")
xlim(positions([1 end]))
grid on
box off
end

function labelProfiles(layout, labels)
xlabel(layout, "North position (m)")
key = legend(labels, Orientation="horizontal", Box="off", FontSize=10);
key.Layout.Tile = 'north';
end
