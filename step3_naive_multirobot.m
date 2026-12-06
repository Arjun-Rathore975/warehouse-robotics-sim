%% Step 3 - Many robots, each running A* on its own (the naive baseline)
% Every robot plans the shortest route as if it were ALONE in the warehouse.
% We then replay all routes at the same time and count the collisions.
clear; clc; close all;
addpath('src');
W = make_warehouse();
if ~exist('results', 'dir'); mkdir('results'); end

%% Part A - one scenario with 8 robots, shown in detail
rng(1);                                    % same random tasks every run
n = 8;
[starts, picks, drops] = random_tasks(W, n);
paths = cell(n, 1);
for i = 1:n
    leg1 = astar_grid(W.grid, starts(i,:), picks(i,:));
    leg2 = astar_grid(W.grid, picks(i,:),  drops(i,:));
    paths{i} = [leg1; leg2(2:end,:)];      % charger -> pick -> drop
end
C = count_conflicts(paths);
robotsHit = unique(C.events(:, 2:3));
fprintf('8 robots, independent A*:\n');
fprintf('  vertex conflicts %d, swap conflicts %d, total %d\n', C.vertex, C.swap, C.total);
fprintf('  robots involved in at least one collision: %d of %d\n', numel(robotsHit), n);
if C.total > 0
    fprintf('  first collision at t = %d s\n', min(C.events(:,1)));
end

% Plot every route plus the collision spots
fig = figure('Color', 'w');
ax = plot_warehouse(W);  legend(ax, 'off');
cols = lines(n);
for i = 1:n
    plot(ax, paths{i}(:,2), paths{i}(:,1), '-', 'Color', cols(i,:), 'LineWidth', 1.8);
    plot(ax, starts(i,2), starts(i,1), 'o', 'MarkerFaceColor', cols(i,:), ...
         'MarkerEdgeColor', 'k', 'MarkerSize', 7);
end
if C.total > 0
    plot(ax, C.events(:,5), C.events(:,4), 'rx', 'MarkerSize', 14, 'LineWidth', 3);
end
title(ax, sprintf('Independent A*, %d robots: %d collisions', n, C.total));
drawnow;
exportgraphics(fig, fullfile('results', 'step3_naive_routes.png'), 'Resolution', 200);

%% Part B - Monte Carlo: how bad does it get as the fleet grows?
fleet  = 2:2:14;
trials = 100;
meanConf = zeros(size(fleet));
pctAny   = zeros(size(fleet));
fprintf('\nMonte Carlo (%d random task sets per fleet size):\n', trials);
for k = 1:numel(fleet)
    n = fleet(k);
    tot = zeros(trials, 1);
    for tr = 1:trials
        [s, p, d] = random_tasks(W, n);
        P = cell(n, 1);
        for i = 1:n
            a = astar_grid(W.grid, s(i,:), p(i,:));
            b = astar_grid(W.grid, p(i,:), d(i,:));
            P{i} = [a; b(2:end,:)];
        end
        tot(tr) = count_conflicts(P).total;
    end
    meanConf(k) = mean(tot);
    pctAny(k)   = 100 * mean(tot > 0);
    fprintf('  %2d robots: %5.1f collisions on average, %3.0f%% of runs have >= 1\n', ...
            n, meanConf(k), pctAny(k));
end

fig2 = figure('Color', 'w', 'Position', [100 100 900 380]);
tiledlayout(fig2, 1, 2, 'TileSpacing', 'compact');
nexttile; plot(fleet, meanConf, 'o-', 'LineWidth', 2); grid on;
xlabel('Number of robots'); ylabel('Collisions per run (mean)');
title('Collisions grow fast with fleet size');
nexttile; plot(fleet, pctAny, 's-', 'LineWidth', 2); grid on; ylim([0 100]);
xlabel('Number of robots'); ylabel('% of runs with a collision');
title('Chance of at least one collision');
drawnow;
exportgraphics(fig2, fullfile('results', 'step3_naive_montecarlo.png'), 'Resolution', 200);
fprintf('\nSaved results/step3_naive_routes.png and results/step3_naive_montecarlo.png\n');
