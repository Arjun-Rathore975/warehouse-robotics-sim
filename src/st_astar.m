function [path, info] = st_astar(G, start, goal, t0, occ, me)
%ST_ASTAR Space-time A*: shortest path that avoids other robots' reservations.
%   [path, info] = st_astar(G, start, goal, t0, occ, me)
%
%   Like astar_grid, but the search state is (cell, time) and the robot may
%   also WAIT in place. Based on Cooperative A* (Silver 2005).
%
%   G      logical grid, true = blocked
%   start  [row col] where the robot is at time t0
%   goal   [row col]
%   t0     start timestep
%   occ    reservation table [numCells x Tmax]: occ(cell,t) = id of the robot
%          that has reserved that cell at time t (0 = free)
%   me     this robot's id (its own reservations don't block it)
%
%   path   [K x 2] one cell per timestep, from t0 to the arrival time
%   info.arrival   timestep the goal is reached
%   info.expanded  states expanded
%   info.waits     number of wait actions in the path

[nr, nc] = size(G);
N    = nr * nc;
Tmax = size(occ, 2);
s = sub2ind([nr nc], start(1), start(2));
q = sub2ind([nr nc], goal(1),  goal(2));

% Heuristic: TRUE distance to the goal around shelves (BFS), better than
% Manhattan and still never overestimates -> A* stays optimal.
D = bfs_dist(G, goal);
path = [];  info = struct('arrival', inf, 'expanded', 0, 'waits', 0);
if isinf(D(s)), return; end

S = N * Tmax;                        % state id = cell + N*(t-1)
g      = inf(S, 1);
parent = zeros(S, 1, 'int32');
closed = false(S, 1);

s0 = s + N * (t0 - 1);
g(s0) = 0;
openIds = s0;  openF = D(s);  openH = D(s);
moves = [0 0; -1 0; 1 0; 0 -1; 0 1];   % wait, up, down, left, right
found = 0;

while ~isempty(openIds)
    [~, k] = min(openF + 1e-6 * openH);   % lowest f, ties -> closer to goal
    cur = openIds(k);
    openIds(k) = [];  openF(k) = [];  openH(k) = [];
    if closed(cur), continue; end
    closed(cur) = true;
    info.expanded = info.expanded + 1;

    cell = mod(cur - 1, N) + 1;
    t    = floor((cur - 1) / N) + 1;
    if cell == q, found = cur; break; end
    if t >= Tmax, continue; end
    [r, c] = ind2sub([nr nc], cell);

    for m = 1:5
        rr = r + moves(m,1);  cc = c + moves(m,2);
        if rr < 1 || rr > nr || cc < 1 || cc > nc || G(rr, cc), continue; end
        v = sub2ind([nr nc], rr, cc);
        % Vertex conflict: someone else has reserved v at t+1
        o = occ(v, t + 1);
        if o ~= 0 && o ~= me, continue; end
        % Swap conflict: robot k is in v at t and moves into our cell at t+1
        if m > 1
            k2 = occ(v, t);
            if k2 ~= 0 && k2 ~= me && occ(cell, t + 1) == k2, continue; end
        end
        ns = v + N * t;
        if closed(ns), continue; end
        gNew = g(cur) + 1;
        if gNew < g(ns)
            g(ns) = gNew;  parent(ns) = cur;
            openIds(end+1) = ns;  openF(end+1) = gNew + D(v);  openH(end+1) = D(v); %#ok<AGROW>
        end
    end
end

if found == 0, return; end          % no path within Tmax

ids = found;
while ids(end) ~= s0
    ids(end+1) = parent(ids(end)); %#ok<AGROW>
end
ids   = flip(double(ids));
cells = mod(ids - 1, N) + 1;
[pr, pc] = ind2sub([nr nc], cells(:));
path = [pr pc];
info.arrival = floor((found - 1) / N) + 1;
info.waits   = sum(all(diff(path) == 0, 2));
end

function D = bfs_dist(G, goal)
% Distance (in moves) from every cell to the goal, going around obstacles.
[nr, nc] = size(G);
D = inf(nr * nc, 1);
q = sub2ind([nr nc], goal(1), goal(2));
D(q) = 0;  queue = q;  head = 1;
moves = [-1 0; 1 0; 0 -1; 0 1];
while head <= numel(queue)
    cur = queue(head);  head = head + 1;
    [r, c] = ind2sub([nr nc], cur);
    for m = 1:4
        rr = r + moves(m,1);  cc = c + moves(m,2);
        if rr < 1 || rr > nr || cc < 1 || cc > nc || G(rr, cc), continue; end
        v = sub2ind([nr nc], rr, cc);
        if isinf(D(v))
            D(v) = D(cur) + 1;
            queue(end+1) = v; %#ok<AGROW>
        end
    end
end
end
