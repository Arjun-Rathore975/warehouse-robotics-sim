%% Step 6 - Task allocation: which robot should take which order?
% Same lifelong warehouse as step 5, but now there is a pool of 30 open orders
% and we compare three ways of handing them out:
%
%   random  - a free robot takes any open order and any packing station (baseline)
%   greedy  - a free robot takes the NEAREST open order and the NEAREST station
%   optimal - every 3 s, all robots still driving to a pick are re-matched to the
%             open orders to minimise TOTAL distance (Hungarian algorithm,
%             MATLAB's built-in matchpairs). Stations are chosen by distance PLUS
%             the queue already heading there.
%
% Each case is run with 3 random seeds; the plot shows mean and spread.
% Runtime: a few minutes.
clear; clc; close all;
addpath('src');
W = make_warehouse();
if ~exist('results', 'dir'); mkdir('results'); end

base     = struct('T', 480, 'warmup', 60, 'window', 16, 'replan', 3, ...
                  'pickTime', 3, 'dropTime', 10, 'nOpen', 30);
policies = {'random', 'greedy', 'optimal'};
fleet    = [8 16 24 32];
seeds    = 1:3;

thr  = nan(numel(policies), numel(fleet), numel(seeds));   % orders/hour
lead = thr;  wait = thr;  coll = thr;

for p = 1:numel(policies)
    for k = 1:numel(fleet)
        for s = seeds
            o = base;  o.alloc = policies{p};  o.seed = s;
            R = lifelong_sim(W, fleet(k), o);
            thr(p,k,s)  = R.perHour;
            lead(p,k,s) = R.leadTime;
            wait(p,k,s) = 100 * R.waitFrac;
            coll(p,k,s) = R.collisions;
        end
        fprintf('%-8s %2d robots: %5.0f orders/h, order lead time %4.0f s, waiting %4.1f%%\n', ...
                policies{p}, fleet(k), mean(thr(p,k,:)), mean(lead(p,k,:)), mean(wait(p,k,:)));
    end
end
assert(all(coll(:) == 0), 'Collisions found - check the planner!');

%% ---- Summary table (mean over seeds) ----
mT = mean(thr, 3);  sT = std(thr, 0, 3);  mL = mean(lead, 3);  mW = mean(wait, 3);
fprintf('\nThroughput gain over random allocation:\n');
fprintf('robots |   greedy   |  optimal\n');
for k = 1:numel(fleet)
    fprintf('  %2d   |  %+5.1f%%    |  %+5.1f%%\n', fleet(k), ...
            100*(mT(2,k)/mT(1,k) - 1), 100*(mT(3,k)/mT(1,k) - 1));
end
fprintf('\nOrder lead time (arrival -> delivered) at 24 robots: random %.0f s, greedy %.0f s, optimal %.0f s\n', ...
        mL(1,3), mL(2,3), mL(3,3));

%% ---- Plots ----
fig = figure('Color', 'w', 'Position', [100 100 1250 400], 'Visible', 'off');
cols = lines(3);

subplot(1,3,1); hold on;
for p = 1:3
    errorbar(fleet, mT(p,:), sT(p,:), 'o-', 'Color', cols(p,:), 'LineWidth', 2, 'MarkerFaceColor', cols(p,:));
end
yline(size(W.drops,1) * 3600 / base.dropTime, 'r:', 'Packing station limit', 'LineWidth', 1.5);
grid on; xlabel('Number of robots'); ylabel('Orders per hour');
title('Throughput'); legend(policies, 'Location', 'northwest');

subplot(1,3,2); hold on;
for p = 1:3, plot(fleet, mL(p,:), 'o-', 'Color', cols(p,:), 'LineWidth', 2, 'MarkerFaceColor', cols(p,:)); end
grid on; xlabel('Number of robots'); ylabel('Seconds');
title('Order lead time (arrival \rightarrow delivered)'); legend(policies, 'Location', 'northwest');

subplot(1,3,3); hold on;
for p = 1:3, plot(fleet, mW(p,:), 'o-', 'Color', cols(p,:), 'LineWidth', 2, 'MarkerFaceColor', cols(p,:)); end
grid on; xlabel('Number of robots'); ylabel('% of robot time');
title('Time waiting for traffic'); legend(policies, 'Location', 'northwest');

sgtitle('Step 6: task allocation policies (mean of 3 seeds, error bars = 1 std)');
exportgraphics(fig, fullfile('results', 'step6_allocation.png'), 'Resolution', 200);
fprintf('Saved results/step6_allocation.png\n');
