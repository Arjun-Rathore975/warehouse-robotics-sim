%% Step 4 - Conflict-free planning with a space-time reservation table
% Same jobs as step 3, but robots plan one after another and avoid the
% cells (and times) already reserved by robots that planned before them.
clear; clc; close all;
addpath('src');
W = make_warehouse();
if ~exist('results', 'dir'); mkdir('results'); end

%% Part A - the same 8-robot scenario as step 3
rng(1);
n = 8;
[starts, picks, drops] = random_tasks(W, n);
naive = naivePlan(W, starts, picks, drops);
[safe, R] = prioritized_plan(W, starts, picks, drops);

Cn = count_conflicts(naive);
Cs = count_conflicts(safe(~cellfun(@isempty, safe)));
fprintf('Same 8 jobs:            naive A*   reservation table\n');
fprintf('  collisions            %8d   %8d\n', Cn.total, Cs.total);
fprintf('  sum of costs (s)      %8d   %8d\n', sumCost(naive), sumCost(safe));
fprintf('  makespan (s)          %8d   %8d\n', makespan(naive), makespan(safe));
fprintf('  waits                        -   %8d\n', R.waits);
fprintf('  robots that failed           -   %8d\n', numel(R.failed));
assert(Cs.total == 0, 'Reservation-table plan still has collisions!');

%% Part B - Monte Carlo, same random jobs given to both planners
fleet  = 2:2:14;
trials = 100;
res = zeros(numel(fleet), 6);   % [naiveConf safeConf delay% fail% tNaive tSafe]
fprintf('\nMonte Carlo (%d runs per fleet size):\n', trials);
fprintf('robots | naive collisions | safe collisions | extra time | failed runs | plan time naive / safe\n');
for k = 1:numel(fleet)
    n = fleet(k);
    cn = zeros(trials,1); cs = cn; dl = cn; fl = cn; tn = cn; ts = cn;
    for tr = 1:trials
        [s, p, d] = random_tasks(W, n);
        tic; P1 = naivePlan(W, s, p, d); tn(tr) = toc;
        tic; [P2, R2] = prioritized_plan(W, s, p, d); ts(tr) = toc;
        cn(tr) = count_conflicts(P1).total;
        ok = ~cellfun(@isempty, P2);
        cs(tr) = count_conflicts(P2(ok)).total;
        fl(tr) = ~isempty(R2.failed);
        % Extra time = how much longer the safe routes are (only robots that succeeded)
        dl(tr) = 100 * (sumCost(P2(ok)) / sumCost(P1(ok)) - 1);
    end
    res(k,:) = [mean(cn) mean(cs) mean(dl) 100*mean(fl) 1000*mean(tn) 1000*mean(ts)];
    fprintf('  %2d   |      %5.1f       |      %4.1f       |   %4.1f%%   |    %3.0f%%     |  %4.0f / %4.0f ms\n', ...
            n, res(k,:));
end

fig = figure('Color', 'w', 'Position', [100 100 1000 380]);
tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
nexttile;
plot(fleet, res(:,1), 'o-', 'LineWidth', 2); hold on;
plot(fleet, res(:,2), 's-', 'LineWidth', 2); grid on;
xlabel('Number of robots'); ylabel('Collisions per run (mean)');
legend('Independent A*', 'Reservation table', 'Location', 'northwest');
title('Collisions: naive vs conflict-free');
nexttile;
plot(fleet, res(:,3), 'd-', 'LineWidth', 2); grid on;
xlabel('Number of robots'); ylabel('Extra travel time (%)');
title('The price of safety');
drawnow;
exportgraphics(fig, fullfile('results', 'step4_naive_vs_reservation.png'), 'Resolution', 200);
fprintf('\nSaved results/step4_naive_vs_reservation.png\n');

% ======================================================================
function P = naivePlan(W, s, p, d)
    n = size(s,1);  P = cell(n,1);
    for i = 1:n
        a = astar_grid(W.grid, s(i,:), p(i,:));
        b = astar_grid(W.grid, p(i,:), d(i,:));
        P{i} = [a; b(2:end,:)];
    end
end
function c = sumCost(P)      % total robot-seconds (moves + waits)
    c = sum(cellfun(@(x) max(size(x,1) - 1, 0), P));
end
function m = makespan(P)     % when the last robot finishes
    m = max(cellfun(@(x) max(size(x,1) - 1, 0), P));
end
