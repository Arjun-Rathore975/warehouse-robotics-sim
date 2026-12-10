function [P, n] = plan_helper(goal, x, y)
%PLAN_HELPER Path for the Simulink robot (called from the Navigator block).
%   [P, n] = plan_helper(goal, x, y)
%   goal 1 = a random pick cell, 2 = a random packing station, 3 = nearest charger
%   x, y = robot position in metres (x = column, y = row, 1 cell = 1 m)
%   P    = 400 x 2 waypoints [x y] in metres (first n rows are the path)
%
%   This runs as normal MATLAB (coder.extrinsic), so it can reuse the same A*
%   planner as steps 1-6.
persistent W
if isempty(W)
    W = make_warehouse();
    rng(7);
end
G = W.grid;
[nr, nc] = size(G);

% Robot's current cell (if it is between cells, use the nearest free one)
r = min(max(round(y), 1), nr);  c = min(max(round(x), 1), nc);
if G(r, c)
    [fr, fc] = find(~G);
    [~, k] = min((fr - y).^2 + (fc - x).^2);
    r = fr(k);  c = fc(k);
end
start = [r c];

switch goal
    case 1
        g = W.picks(randi(size(W.picks,1)), :);
    case 2
        g = W.drops(randi(size(W.drops,1)), :);
    otherwise   % nearest charger by walking distance
        d = zeros(size(W.chargers,1), 1);
        for j = 1:numel(d)
            D = dist_map(G, W.chargers(j,:));
            d(j) = D(sub2ind([nr nc], r, c));
        end
        [~, j] = min(d);
        g = W.chargers(j, :);
end

path = astar_grid(G, start, g);
P = zeros(400, 2);
n = size(path, 1);
P(1:n, :) = [path(:,2) path(:,1)];     % [x y] = [column row]
end
