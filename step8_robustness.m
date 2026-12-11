%% Step 8 - Robustness: what happens when things go wrong?
% Real warehouses have spills, blocked aisles and broken robots. This step
% throws three kinds of trouble at the fleet (24 robots, optimal allocation)
% and measures how much throughput drops and whether it recovers:
%   A) An aisle closes for 5 minutes (t = 300-600 s), then reopens
%        - the central cross-aisle between the two shelf blocks
%        - the east access lane between the shelves and the packing stations
%   B) Robots break down at t = 300 s and stay where they are (1, 3 or 6)
%   C) The fleet-size curve from step 5, repeated over several seeds so every
%      point gets an error bar
% Every run is checked for collisions (should be 0) - no gridlock allowed.
clear; clc; close all;
addpath('src');
if ~exist('results', 'dir'), mkdir('results'); end

quick = false;                 % true = 3 seeds and fewer fleet sizes (~3x faster)
seeds = 1:5;  fleets = [4 8 12 16 20 24 28 32];
if quick, seeds = 1:3; fleets = [4 8 16 24 32]; end

W = make_warehouse();
n = 24;  T = 900;  bin = 30;           % throughput measured in 30 s bins
base = struct('T', T, 'warmup', 60, 'alloc', 'optimal', 'dropTime', 10);   % same packing time as steps 5-6

% Closure zones
[r, c] = ndgrid(4:17, 16:17);   zoneCentral = [r(:) c(:)];   % between the shelf blocks
[r, c] = ndgrid(2:19, 28:30);   zoneEast    = [r(:) c(:)];   % shelves -> packing stations

scen = struct('name', {}, 'events', {});
scen(end+1) = struct('name', 'Normal',                  'events', struct('t', {}, 'type', {}, 'arg', {}));
scen(end+1) = struct('name', 'Central aisle closed',    'events', struct('t', {300, 600}, 'type', {'close','open'}, 'arg', {zoneCentral, zoneCentral}));
scen(end+1) = struct('name', 'East lane closed',        'events', struct('t', {300, 600}, 'type', {'close','open'}, 'arg', {zoneEast, zoneEast}));
scen(end+1) = struct('name', '1 robot breaks down',     'events', struct('t', 300, 'type', 'kill', 'arg', 1));
scen(end+1) = struct('name', '3 robots break down',     'events', struct('t', 300, 'type', 'kill', 'arg', 3));
scen(end+1) = struct('name', '6 robots break down',     'events', struct('t', 300, 'type', 'kill', 'arg', 6));

%% A + B: disruption runs
edges = 0:bin:T;  nb = numel(edges) - 1;
rate  = zeros(numel(scen), numel(seeds), nb);      % orders/hour in each bin
coll  = zeros(numel(scen), numel(seeds));
lostO = zeros(numel(scen), numel(seeds));
fprintf('A+B: %d scenarios x %d seeds, %d robots, %d s each\n', numel(scen), numel(seeds), n, T);
tAll = tic;
for s = 1:numel(scen)
    for k = 1:numel(seeds)
        o = base;  o.seed = seeds(k);  o.events = scen(s).events;
        tic;
        R = lifelong_sim(W, n, o);
        rate(s,k,:) = histcounts(R.delivT, edges) * 3600 / bin;
        coll(s,k)   = R.collisions;
        lostO(s,k)  = R.lost;
        fprintf('  %-22s seed %d: %4.0f orders/h, %d collisions (%.0f s)\n', ...
                scen(s).name, seeds(k), mean(rate(s,k,3:end)), R.collisions, toc);
    end
end
save(fullfile('results', 'step8_results.mat'), 'scen', 'seeds', 'rate', 'coll', 'lostO', 'edges');

% Throughput before / during / after, relative to the normal run (same seeds)
tc  = edges(1:end-1) + bin/2;                       % bin centres
win = @(a, b) tc > a & tc <= b;
avg = @(s, w) mean(rate(s,:,w), 'all');
fprintf('\n--- Disruptions (%d robots, mean of %d seeds) ---\n', n, numel(seeds));
fprintf('%-22s %8s %8s %8s %8s %6s\n', 'Scenario', 'before', 'during', 'after', 'change', 'lost');
drop = zeros(numel(scen), 1);  recov = nan(numel(scen), 1);
for s = 1:numel(scen)
    isKill = any(strcmp({scen(s).events.type}, 'kill'));
    wD = win(300, 600);  if isKill, wD = win(330, T); end   % failures are permanent
    drop(s) = 100 * (avg(s, wD) / avg(1, wD) - 1);
    fprintf('%-22s %8.0f %8.0f %8.0f %+7.1f%% %6.1f\n', scen(s).name, ...
            avg(s, win(60, 300)), avg(s, win(300, 600)), avg(s, win(600, T)), drop(s), mean(lostO(s,:)));
    % Recovery after an aisle reopens: first time the 1-minute average is
    % back within 10% of normal
    if ~isKill && s > 1
        m  = movmean(squeeze(mean(rate(s,:,:), 2)), 2);
        m0 = movmean(squeeze(mean(rate(1,:,:), 2)), 2);
        j  = find(tc > 600 & m' >= 0.9 * m0', 1);
        if ~isempty(j), recov(s) = tc(j) - 600; end
    end
end
for s = find(~isnan(recov))'
    fprintf('%s: back to normal %.0f s after reopening\n', scen(s).name, recov(s));
end
kills = [1 3 6];
for j = 1:3
    s = 3 + j;
    fprintf('%d broken robots (%.0f%% of fleet) -> throughput %+.1f%%\n', kills(j), 100*kills(j)/n, drop(s));
end
fprintf('Collisions in all disruption runs: %d\n', sum(coll, 'all'));

%% C: fleet-size curve with error bars
fprintf('\nC: fleet sizes %s x %d seeds\n', mat2str(fleets), numel(seeds));
thr = zeros(numel(fleets), numel(seeds));  collC = 0;
for f = 1:numel(fleets)
    for k = 1:numel(seeds)
        o = struct('T', 480, 'warmup', 60, 'alloc', 'optimal', 'dropTime', 10, 'seed', seeds(k));
        R = lifelong_sim(W, fleets(f), o);
        thr(f,k) = R.perHour;  collC = collC + R.collisions;
    end
    fprintf('  %2d robots: %5.0f +/- %3.0f orders/h\n', fleets(f), mean(thr(f,:)), std(thr(f,:)));
end
fprintf('Collisions in all fleet runs: %d\n', collC);
save(fullfile('results', 'step8_results.mat'), 'fleets', 'thr', '-append');

T8 = table(fleets', mean(thr, 2), std(thr, 0, 2), 'VariableNames', {'robots', 'mean_per_hour', 'std_per_hour'});
writetable(T8, fullfile('results', 'step8_fleet.csv'));
T9 = table(string({scen.name})', drop, mean(lostO, 2), 'VariableNames', {'scenario', 'change_pct', 'lost_orders'});
writetable(T9, fullfile('results', 'step8_disruptions.csv'));
fprintf('Total time: %.1f min\n', toc(tAll) / 60);

%% Plots
cols = [0.2 0.2 0.2; 0.2 0.5 1; 0.85 0.2 0.2; 0.95 0.65 0.2; 0.85 0.45 0.1; 0.55 0.25 0.05];
sm = @(s) movmean(squeeze(mean(rate(s,:,:), 2)), 2);

f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1300 800]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');

% 1) Where the trouble is
ax = nexttile(tl);
plot_warehouse(W, ax);
fill(ax, [15.5 17.5 17.5 15.5], [3.5 3.5 17.5 17.5], [0.2 0.5 1], 'FaceAlpha', 0.35, 'EdgeColor', [0.2 0.5 1], 'DisplayName', 'Central aisle');
fill(ax, [27.5 30.5 30.5 27.5], [1.5 1.5 19.5 19.5], [0.85 0.2 0.2], 'FaceAlpha', 0.35, 'EdgeColor', [0.85 0.2 0.2], 'DisplayName', 'East lane');
title(ax, 'Closure zones');

% 2) Aisle closures over time
ax = nexttile(tl);  hold(ax, 'on');
xregion(ax, 300, 600, 'FaceColor', [0.9 0.9 0.9], 'HandleVisibility', 'off');
for s = 1:3, plot(ax, tc, sm(s), 'LineWidth', 1.8, 'Color', cols(s,:), 'DisplayName', scen(s).name); end
xlabel(ax, 'time (s)'); ylabel(ax, 'orders / hour'); grid(ax, 'on'); xlim(ax, [60 T]);
legend(ax, 'Location', 'southwest'); title(ax, 'Aisle closed from 300 to 600 s');

% 3) Breakdowns over time
ax = nexttile(tl);  hold(ax, 'on');
xline(ax, 300, '--k', 'breakdown', 'HandleVisibility', 'off');
for s = [1 4 5 6], plot(ax, tc, sm(s), 'LineWidth', 1.8, 'Color', cols(s,:), 'DisplayName', scen(s).name); end
xlabel(ax, 'time (s)'); ylabel(ax, 'orders / hour'); grid(ax, 'on'); xlim(ax, [60 T]);
legend(ax, 'Location', 'southwest'); title(ax, 'Robots break down at 300 s');

% 4) Summary
ax = nexttile(tl);
b = barh(ax, drop(2:end), 'FaceColor', 'flat');
b.CData = cols(2:end, :);
yticks(ax, 1:numel(scen)-1); yticklabels(ax, {scen(2:end).name}); xlabel(ax, 'throughput change vs normal (%)');
grid(ax, 'on'); title(ax, 'Cost of each disruption');
hold(ax, 'on');
plot(ax, -100 * kills / n, 3:5, 'kx', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'if loss were proportional');
legend(ax, 'show', 'Location', 'southwest');
exportgraphics(f, fullfile('results', 'step8_disruptions.png'), 'Resolution', 150);
close(f);

f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 800 500]);
errorbar(fleets, mean(thr, 2), std(thr, 0, 2), 'o-', 'LineWidth', 1.8, 'MarkerFaceColor', 'auto');
yline(size(W.drops,1) * 3600 / 10, 'r:', 'Packing station limit', 'LineWidth', 1.5);
xlabel('robots'); ylabel('orders / hour'); grid on;
title(sprintf('Throughput vs fleet size (mean \\pm std, %d seeds)', numel(seeds)));
exportgraphics(f, fullfile('results', 'step8_fleet_errorbars.png'), 'Resolution', 150);
close(f);
fprintf('\nSaved results/step8_disruptions.png, step8_fleet_errorbars.png and CSVs\n');
