%% Step 7 - One robot in Simulink + Stateflow
% Steps 1-6 treated a robot as a dot that hops 1 cell per second.
% Here one robot gets real physics and a real controller:
%   Stateflow chart  : the robot's job logic (pick -> pack -> charge when low)
%   Navigator        : A* path + Pure Pursuit path following
%   Dynamics         : differential drive, motor lag, acceleration limits
%   Battery          : drains while driving, charges at the charger
% The question: how fast is a "1 m/s" robot really, once it has to
% accelerate, brake and turn corners? That checks the grid assumption
% used in steps 5-6.
clear; clc; close all;
addpath('src');
if ~exist('results', 'dir'), mkdir('results'); end
clear plan_helper            % reset its random goals so every run is the same

%% Parameters (the model reads these from the workspace)
x0       = [4; 22; 0; 0; 0];   % start on charger 1: [x y heading v w]
battery0 = 50;                 % % at start
Tsim     = 600;                % simulate 10 minutes

%% Build the model (only the first time) and run it
mdl = 'robot_sim';
if ~exist([mdl '.slx'], 'file')
    build_robot_model(mdl);
end
load_system(mdl);
tic;
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
fprintf('Simulated %d s in %.1f s of compute\n', Tsim, toc);

%% Pull out the logs
S  = out.get('stateLog');    t = S.Time;   X = squeeze(S.Data);
if size(X,1) == 5 && size(X,2) ~= 5, X = X.'; end     % make it N x 5
Bt = out.get('batteryLog');  B = interp1(Bt.Time, squeeze(Bt.Data), t, 'previous', 'extrap');
Mt = out.get('modeLog');     M = interp1(Mt.Time, squeeze(Mt.Data), t, 'previous', 'extrap');

x = X(:,1);  y = X(:,2);  v = X(:,4);
dt = [diff(t); 0];

modeNames = {'Idle','ToPick','Picking','ToPack','Packing','ToCharger','Charging'};
modeTime  = accumarray(max(M,1), dt, [7 1]);

%% Metrics
jobs      = sum(diff(M) ~= 0 & M(2:end) == 5);      % times it arrived at packing
dist      = sum(abs(v) .* dt);
driving   = ismember(M, [2 4 6]);
tDrive    = sum(dt(driving));
vEff      = sum(abs(v(driving)) .* dt(driving)) / tDrive;
pctCharge = 100 * modeTime(7) / Tsim;

W = make_warehouse();
inShelf = sum(W.grid(sub2ind(size(W.grid), round(y), round(x))));

fprintf('\n--- Step 7 results (%d s) ---\n', Tsim);
fprintf('Jobs completed         : %d\n', jobs);
fprintf('Distance driven        : %.0f m\n', dist);
fprintf('Effective speed driving: %.2f m/s  (grid model assumed 1.00)\n', vEff);
fprintf('Time charging          : %.1f %%\n', pctCharge);
fprintf('Battery end            : %.1f %%\n', B(end));
fprintf('Samples inside shelves : %d (should be 0)\n', inShelf);
fprintf('\nTime in each mode:\n');
for k = 1:7, fprintf('  %-10s %6.1f s\n', modeNames{k}, modeTime(k)); end

T = table(jobs, dist, vEff, pctCharge, B(end), inShelf, ...
    'VariableNames', {'jobs','distance_m','effSpeed_mps','pctCharging','batteryEnd','inShelf'});
writetable(T, fullfile('results', 'step7_metrics.csv'));

%% Plots
cols = [0.6 0.6 0.6; 0.2 0.5 1; 0.1 0.3 0.8; 0.95 0.55 0.1; 0.8 0.35 0; 0.85 0.2 0.2; 0.2 0.7 0.3];
f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1300 750]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');

% 1) Path on the map, coloured by mode
ax = nexttile(tl, [2 1]);
plot_warehouse(W, ax);
for k = [2 4 6]
    idx = find(M == k);
    scatter(ax, x(idx), y(idx), 4, cols(k,:), 'filled', 'DisplayName', ['Driving: ' modeNames{k}]);
end
title(ax, sprintf('Robot path (%d jobs in %d s)', jobs, Tsim));

% 2) Battery
ax = nexttile(tl);
plot(ax, t, B, 'k', 'LineWidth', 1.5); hold(ax, 'on');
yline(ax, 30, '--r', 'go charge'); yline(ax, 90, '--g', 'full enough');
idx = M == 7;
scatter(ax, t(idx), B(idx), 6, cols(7,:), 'filled');
xlabel(ax, 'time (s)'); ylabel(ax, 'battery (%)'); ylim(ax, [0 100]); grid(ax, 'on');
title(ax, 'Battery (green = charging)');

% 3) Speed + mode
ax = nexttile(tl);
yyaxis(ax, 'left');  plot(ax, t, v, 'LineWidth', 1); ylabel(ax, 'speed (m/s)');
yline(ax, 1, ':', 'grid model 1 m/s');
yyaxis(ax, 'right'); stairs(ax, t, M, 'LineWidth', 1);
yticks(ax, 1:7); yticklabels(ax, modeNames); ylim(ax, [0.5 7.5]);
xlabel(ax, 'time (s)'); grid(ax, 'on');
title(ax, sprintf('Speed and mode (effective %.2f m/s while driving)', vEff));

exportgraphics(f, fullfile('results', 'step7_robot.png'), 'Resolution', 150);
close(f);
fprintf('\nSaved results/step7_robot.png and results/step7_metrics.csv\n');
