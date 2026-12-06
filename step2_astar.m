%% Step 2 - Our own A* vs Dijkstra on the warehouse grid
clear; clc; close all;
addpath('src');
W = make_warehouse();

start = W.chargers(1,:);   % robot starts at charger 1 (bottom left)
pick  = [3 27];            % a pick cell at the far top-right shelf
drop  = W.drops(1,:);      % then delivers to packing station 1

% --- Same trip, two algorithms -----------------------------------------
[pA, iA] = astar_grid(W.grid, start, pick, true);    % A*
[pD, iD] = astar_grid(W.grid, start, pick, false);   % Dijkstra
[pB, iB] = astar_grid(W.grid, pick,  drop, true);    % second leg

fprintf('Charger -> pick cell\n');
fprintf('  %-9s path length %3d m, cells expanded %4d\n', 'A*',       iA.cost, iA.expanded);
fprintf('  %-9s path length %3d m, cells expanded %4d\n', 'Dijkstra', iD.cost, iD.expanded);
fprintf('  A* did %.0f%% less search work for the same path length\n', ...
        100 * (1 - iA.expanded / iD.expanded));
fprintf('Pick -> packing station: %d m\n', iB.cost);
fprintf('Full trip: %d m\n', iA.cost + iB.cost);

% --- Checks (these become unit tests later) ----------------------------
checkPath(W.grid, pA, start, pick);
checkPath(W.grid, pB, pick,  drop);
assert(iA.cost == iD.cost, 'A* and Dijkstra disagree on the shortest length!');
fprintf('All path checks passed.\n');

% --- Plot: what each algorithm explored --------------------------------
fig = figure('Color', 'w', 'Position', [100 100 1100 450]);
tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
showSearch(nexttile, W, iD, pD, start, pick, ...
    sprintf('Dijkstra: %d cells expanded', iD.expanded));
showSearch(nexttile, W, iA, pA, start, pick, ...
    sprintf('A*: %d cells expanded', iA.expanded));
drawnow;
exportgraphics(fig, fullfile('results', 'step2_astar_vs_dijkstra.png'), 'Resolution', 200);
fprintf('Saved results/step2_astar_vs_dijkstra.png\n');

% ======================================================================
function showSearch(ax, W, info, path, s, g, ttl)
    plot_warehouse(W, ax);
    legend(ax, 'off');
    [er, ec] = find(info.closed);
    hE = plot(ax, ec, er, 's', 'MarkerSize', 5, ...
              'MarkerFaceColor', [1 0.85 0.85], 'MarkerEdgeColor', 'none');
    hPath = plot(ax, path(:,2), path(:,1), '-', 'Color', [0.85 0.1 0.1], 'LineWidth', 2.5);
    plot(ax, s(2), s(1), 'ko', 'MarkerFaceColor', 'g', 'MarkerSize', 9);
    plot(ax, g(2), g(1), 'kp', 'MarkerFaceColor', 'y', 'MarkerSize', 14);
    title(ax, ttl);
    legend(ax, [hE hPath], {'Expanded cells', 'Path'}, 'Location', 'southoutside', ...
           'Orientation', 'horizontal');
end

function checkPath(G, path, s, g)
    assert(~isempty(path), 'No path found.');
    assert(isequal(path(1,:), s) && isequal(path(end,:), g), 'Path has wrong ends.');
    steps = abs(diff(path));
    assert(all(sum(steps, 2) == 1), 'Path jumps (not one cell per step).');
    idx = sub2ind(size(G), path(:,1), path(:,2));
    assert(~any(G(idx)), 'Path goes through a wall or shelf.');
end
