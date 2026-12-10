%% Step 5 - Lifelong operation: how many robots does this warehouse need?
% Steps 3-4 gave each robot ONE job and let it vanish at the end. Real warehouses
% never stop: robots pick, deliver to a packing station, and immediately get the
% next order. This step runs the whole fleet non-stop for 10 simulated minutes,
% replanning every 3 s with Windowed Cooperative A* (rolling horizon), and
% measures throughput as the fleet grows.
%
% Assumptions (1 cell = 1 m, robots move 1 m/s):
%   pick time 3 s (robot lifts the tote), packing time 10 s (a worker takes the
%   item at the station), 4 packing stations. All are in OPTS below - change them.
%
% Runtime: a few minutes in MATLAB (it simulates ~2,000 robot-minutes).
clear; clc; close all;
addpath('src');
W = make_warehouse();
if ~exist('results', 'dir'); mkdir('results'); end

OPTS  = struct('T', 480, 'warmup', 60, 'window', 16, 'replan', 3, ...
               'pickTime', 3, 'dropTime', 10, 'seed', 1);
fleet = [4 8 12 16 20 24 28 32 40];

%% ---- Ideal throughput: what each robot could do with the warehouse to itself ----
% Average job = walk to a random pick + pick + walk to a random station + pack.
rng(0);  nS = 4000;  jobTime = zeros(nS,1);
for k = 1:nS
    pk = W.picks(randi(size(W.picks,1)), :);
    st = W.drops(randi(size(W.drops,1)), :);
    st0 = W.drops(randi(size(W.drops,1)), :);        % where the previous job ended
    Dp = dist_map(W.grid, pk);  Ds = dist_map(W.grid, st);
    jobTime(k) = Dp(sub2ind(size(W.grid), st0(1), st0(2))) + OPTS.pickTime + ...
                 Ds(sub2ind(size(W.grid), pk(1), pk(2)))  + OPTS.dropTime;
end
perRobotIdeal = 3600 / mean(jobTime);
stationCap = size(W.drops,1) * 3600 / OPTS.dropTime;    % max orders/h the stations can pack
fprintf('Average job, robot alone: %.1f s -> %.1f orders/hour per robot\n', mean(jobTime), perRobotIdeal);
fprintf('Packing stations can handle at most %.0f orders/hour\n\n', stationCap);

%% ---- Fleet sweep ----
res = zeros(numel(fleet), 5);   % [perHour waitFrac collisions planFails seconds]
fprintf('robots | orders/h | per robot | ideal | efficiency | waiting | collisions | run time\n');
for k = 1:numel(fleet)
    n = fleet(k);
    tic;  R = lifelong_sim(W, n, OPTS);  el = toc;
    res(k,:) = [R.perHour R.waitFrac R.collisions R.planFails el];
    ideal = min(n * perRobotIdeal, stationCap);
    fprintf('  %3d  |  %6.0f  |   %5.1f   | %5.0f |    %3.0f%%    |  %4.1f%%  |     %d      | %4.0f s\n', ...
            n, R.perHour, R.perHour/n, ideal, 100*R.perHour/ideal, 100*R.waitFrac, R.collisions, el);
    if n == 24, Rdemo = R; end                         % keep one run to animate
end
assert(all(res(:,3) == 0), 'Collisions found - check the planner!');

% Where does adding a robot stop paying off? (marginal throughput < 50% of the first robots')
marg = diff(res(:,1)) ./ diff(fleet(:));
first = marg(1);
kneeIdx = find(marg < 0.5 * first, 1);
if ~isempty(kneeIdx)
    fprintf('\nBeyond ~%d robots each extra robot adds less than half its ideal output.\n', fleet(kneeIdx));
end

%% ---- Plot: throughput vs fleet size ----
fig = figure('Color', 'w', 'Position', [100 100 1100 420], 'Visible', 'off');
subplot(1,2,1);
plot(fleet, res(:,1), 'o-', 'LineWidth', 2); hold on;
plot(fleet, fleet * perRobotIdeal, '--', 'LineWidth', 1.2);
yline(stationCap, 'r:', 'Packing station limit', 'LineWidth', 1.5);
grid on; xlabel('Number of robots'); ylabel('Orders per hour');
title('Throughput vs fleet size');
legend('Simulated (WHCA*)', 'Ideal (no traffic)', 'Location', 'northwest');

subplot(1,2,2);
yyaxis left;  plot(fleet, res(:,1)./fleet(:), 'o-', 'LineWidth', 2); ylabel('Orders/hour per robot');
yyaxis right; plot(fleet, 100*res(:,2), 's-', 'LineWidth', 2);      ylabel('Time waiting for traffic (%)');
grid on; xlabel('Number of robots'); title('Per-robot productivity and congestion');
drawnow;
exportgraphics(fig, fullfile('results', 'step5_throughput.png'), 'Resolution', 200);
fprintf('Saved results/step5_throughput.png\n');

%% ---- Animation: 24 robots, first 3 minutes ----
gifFile = fullfile('results', 'step5_lifelong.gif');
if exist(gifFile, 'file'), delete(gifFile); end
fa = figure('Color', 'w', 'Position', [100 100 760 520], 'Visible', 'off');
ax = plot_warehouse(W, axes(fa));  legend(ax, 'off');
cols = lines(numel(Rdemo.traj));
h = gobjects(numel(Rdemo.traj), 1);
for i = 1:numel(Rdemo.traj)
    h(i) = plot(ax, Rdemo.traj{i}(1,2), Rdemo.traj{i}(1,1), 'o', 'MarkerSize', 8, ...
                'MarkerFaceColor', cols(i,:), 'MarkerEdgeColor', 'k');
end
for tt = 1:2:181
    for i = 1:numel(h)
        set(h(i), 'XData', Rdemo.traj{i}(tt,2), 'YData', Rdemo.traj{i}(tt,1));
    end
    title(ax, sprintf('24 robots, lifelong operation   t = %3d s', tt - 1));
    drawnow;
    exportgraphics(fa, gifFile, 'Append', true);
end
fprintf('Saved %s\n', gifFile);
