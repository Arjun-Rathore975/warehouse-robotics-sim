function [path, info] = astar_grid(G, start, goal, useHeuristic)
%ASTAR_GRID Shortest path on a 4-connected occupancy grid (our own A*).
%   [path, info] = astar_grid(G, start, goal)
%   [path, info] = astar_grid(G, start, goal, false)   % = Dijkstra (no heuristic)
%
%   G      logical grid, true = blocked
%   start  [row col]
%   goal   [row col]
%   path   [K x 2] list of [row col] cells from start to goal ([] if no path)
%   info.cost      number of moves (each move costs 1 = 1 cell = 1 m)
%   info.expanded  how many cells the search had to expand (= how much work it did)
%   info.closed    logical grid of expanded cells (for plotting the search)

if nargin < 4, useHeuristic = true; end

[nr, nc] = size(G);
N = nr * nc;
s = sub2ind([nr nc], start(1), start(2));
t = sub2ind([nr nc], goal(1),  goal(2));
assert(~G(s) && ~G(t), 'Start or goal is inside a wall/shelf.');

% Heuristic h = Manhattan distance to goal (never overestimates on a
% 4-connected grid, so A* still returns the shortest path).
[R, C] = ndgrid(1:nr, 1:nc);
h = abs(R(:) - goal(1)) + abs(C(:) - goal(2));
if ~useHeuristic, h(:) = 0; end

g      = inf(N, 1);      % cost from start to each cell
f      = inf(N, 1);      % g + h  (estimated total cost through the cell)
parent = zeros(N, 1);    % where we came from (to rebuild the path)
open   = false(N, 1);    % cells waiting to be expanded
closed = false(N, 1);    % cells already expanded

g(s) = 0;  f(s) = h(s);  open(s) = true;
moves = [-1 0; 1 0; 0 -1; 0 1];   % up, down, left, right
expanded = 0;

while any(open)
    % Pick the open cell with the lowest f. Ties -> the one closer to the
    % goal (smaller h), which stops A* wandering between equal options.
    idx = find(open);
    [~, k] = min(f(idx) + 1e-6 * h(idx));
    cur = idx(k);
    if cur == t, break; end

    open(cur) = false;  closed(cur) = true;  expanded = expanded + 1;
    [r, c] = ind2sub([nr nc], cur);

    for m = 1:4
        rr = r + moves(m,1);  cc = c + moves(m,2);
        if rr < 1 || rr > nr || cc < 1 || cc > nc, continue; end
        if G(rr, cc), continue; end                 % wall or shelf
        n = sub2ind([nr nc], rr, cc);
        if closed(n), continue; end
        gNew = g(cur) + 1;
        if gNew < g(n)                              % found a better way to n
            g(n) = gNew;  f(n) = gNew + h(n);
            parent(n) = cur;  open(n) = true;
        end
    end
end

info.cost     = g(t);
info.expanded = expanded;
info.closed   = reshape(closed, nr, nc);

if isinf(g(t))
    path = [];
    return
end

% Walk back from the goal using parent pointers
p = t;  cells = t;
while p ~= s
    p = parent(p);
    cells(end+1) = p; %#ok<AGROW>
end
cells = flip(cells);
[pr, pc] = ind2sub([nr nc], cells(:));
path = [pr pc];
end
