function path = window_astar(G, start, goal, occ, me, D)
%WINDOW_ASTAR Space-time A* over a short time window (Windowed Cooperative A*).
%   path = window_astar(G, start, goal, occ, me, D)
%
%   Plans only the next W steps instead of the whole trip (Silver 2005, WHCA*).
%   This is what makes "lifelong" operation work: robots get new jobs all the
%   time, so plans are short and are redone every few seconds.
%
%   G      logical grid, true = blocked
%   start  [row col] at window time 1
%   goal   [row col]
%   occ    reservation table [numCells x W1]: occ(cell, k) = robot id holding that
%          cell at window step k (0 = free). Column 1 = now.
%   me     this robot's id
%   D      dist_map to the goal (true distance around shelves, the heuristic)
%
%   path   [W1 x 2] one cell per window step, always the full window length:
%          - goal reached and the goal cell stays free to the end of the window:
%            go there and wait on it
%          - otherwise: the reachable cell at the end of the window that is
%            closest to the goal (make as much progress as the traffic allows)
%          - [] if the robot is boxed in (cannot even wait safely)

[nr, nc] = size(G);
N  = nr * nc;
W1 = size(occ, 2);
s  = sub2ind([nr nc], start(1), start(2));
q  = sub2ind([nr nc], goal(1), goal(2));

S      = N * W1;
gcost  = inf(S, 1);
parent = zeros(S, 1);
closed = false(S, 1);

s0 = s;                                  % state id = cell + N*(k-1), k = window step
gcost(s0) = 0;
openIds = s0;  openF = D(s);  openH = D(s);
moves = [0 0; -1 0; 1 0; 0 -1; 0 1];     % wait, up, down, left, right
found = 0;  best = 0;

while ~isempty(openIds)
    [~, j] = min(openF + 1e-6 * openH);
    cur = openIds(j);
    openIds(j) = [];  openF(j) = [];  openH(j) = [];
    if closed(cur), continue; end
    closed(cur) = true;

    cell = mod(cur - 1, N) + 1;
    k    = floor((cur - 1) / N) + 1;

    % Goal: arrive and be able to stay there for the rest of the window
    if cell == q
        hold = occ(q, k:W1);
        if all(hold == 0 | hold == me), found = cur; break; end
    end
    if k == W1
        % End of window. Every node here has the same cost so far (W1-1 steps),
        % so the first one A* pops is the one closest to the goal: take it.
        best = cur;  break
    end

    [r, c] = ind2sub([nr nc], cell);
    for m = 1:5
        rr = r + moves(m,1);  cc = c + moves(m,2);
        if rr < 1 || rr > nr || cc < 1 || cc > nc || G(rr, cc), continue; end
        v = sub2ind([nr nc], rr, cc);
        o = occ(v, k + 1);                           % vertex conflict
        if o ~= 0 && o ~= me, continue; end
        if m > 1                                     % swap conflict
            k2 = occ(v, k);
            if k2 ~= 0 && k2 ~= me && occ(cell, k + 1) == k2, continue; end
        end
        ns = v + N * k;
        if closed(ns) || isinf(D(v)), continue; end
        gNew = gcost(cur) + 1;
        if gNew < gcost(ns)
            gcost(ns) = gNew;  parent(ns) = cur;
            openIds(end+1) = ns;  openF(end+1) = gNew + D(v);  openH(end+1) = D(v); %#ok<AGROW>
        end
    end
end

last = found;
if last == 0, last = best; end
if last == 0, path = []; return; end

ids = last;
while ids(end) ~= s0
    ids(end+1) = parent(ids(end)); %#ok<AGROW>
end
cells = mod(flip(ids(:)) - 1, N) + 1;  cells = cells(:);
cells(end+1:W1, 1) = cells(end);         % pad: wait on the last cell
[pr, pc] = ind2sub([nr nc], cells);
path = [pr pc];
end
