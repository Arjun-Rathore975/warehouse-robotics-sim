function R = lifelong_sim(W, n, opts)
%LIFELONG_SIM Robots work non-stop: pick -> pack -> next order, for opts.T seconds.
%   R = lifelong_sim(W, n, opts)
%
%   Every opts.replan seconds, all robots replan the next opts.window seconds with
%   Windowed Cooperative A* (window_astar) and a shared reservation table, in
%   priority order:
%     1. robots busy picking/packing (they must stay put)
%     2. robots that have been stuck longest (so nobody starves)
%   Robots execute the first opts.replan steps, then everyone replans.
%   This "rolling horizon" idea is what large warehouses use (Li et al. 2021).
%
%   Job cycle for each robot:
%     go to an order's pick cell -> pick (opts.pickTime s) -> go to a packing
%     station -> drop (opts.dropTime s) -> next order.  1 cell = 1 m, speed 1 m/s.
%
%   Orders: a pool of opts.nOpen open orders (random pick cells) is always waiting;
%   when one is taken, a new one arrives. HOW orders and stations are chosen is
%   opts.alloc:
%     'random'  - robot takes a random open order and a random packing station
%                 (the baseline used in step 5)
%     'greedy'  - robot takes the NEAREST open order (true walking distance) and the
%                 nearest packing station
%     'optimal' - every replan, all robots still driving to a pick are re-matched to
%                 the open orders to minimise TOTAL distance (Hungarian algorithm,
%                 MATLAB's matchpairs). Packing station = least total cost of
%                 distance + queue (robots already heading there x packing time).
%
%   R.deliveries   orders delivered after the warm-up
%   R.perHour      throughput, orders per hour
%   R.collisions   vertex + swap conflicts in the executed motion (should be 0)
%   R.waitFrac     share of robot-time spent waiting for traffic
%   R.planFails    times a robot was boxed in and the round was re-planned
%   R.leadTime     mean time from order arriving to being delivered (s)
%   R.emptyFrac    share of driving that was empty (to a pick, not carrying)
%   R.traj         {n x 1} executed [row col] per second (for animation/checks)
%   R.delivT       time of every delivery (s), for throughput-over-time plots
%   R.lost         orders lost because the robot carrying them broke down
%
%   Disruptions (step 8): opts.events is a struct array with fields t, type, arg:
%     type 'close'  arg = [K x 2] cells. The aisle closes at time t: robots outside
%                   can no longer enter; robots already inside finish crossing it.
%     type 'open'   arg = [K x 2] cells. The aisle opens again.
%     type 'kill'   arg = number of robots that break down at time t. They stop
%                   where they are and become obstacles; orders they were carrying
%                   are lost, orders they were heading to go back to the pool.

def = struct('T', 600, 'warmup', 60, 'window', 16, 'replan', 3, ...
             'pickTime', 3, 'dropTime', 3, 'seed', 1, 'alloc', 'random', 'nOpen', 30, ...
             'events', struct('t', {}, 'type', {}, 'arg', {}));
if nargin < 3, opts = struct(); end
f = fieldnames(def);
for i = 1:numel(f), if ~isfield(opts, f{i}), opts.(f{i}) = def.(f{i}); end, end
rng(opts.seed);

G = W.grid;  [nr, nc] = size(G);  Nc = nr * nc;
Gbase  = G;                    % the warehouse with no disruptions
closed = false(nr, nc);        % aisle cells that are currently closed
dead   = false(nr, nc);        % cells with a broken-down robot
evDone = false(1, numel(opts.events));
lost   = 0;
W1 = opts.window + 1;
idx = @(p) sub2ind([nr nc], p(:,1), p(:,2));

% ---- Start positions: chargers, then free cells in the open area at the bottom
[rr, cc] = find(~G(20:23, :));
area = setdiff([rr + 19, cc], [W.chargers; W.drops], 'rows');
area = area(randperm(size(area,1)), :);
cand = [W.chargers(randperm(size(W.chargers,1)), :); area];
assert(n <= size(cand,1), 'Too many robots for this warehouse.');
pos = cand(1:n, :);

% ---- Jobs
phase  = ones(n,1);            % 1 to pick, 2 picking, 3 to pack, 4 packing
dwell  = zeros(n,1);
target = zeros(n,2);
myOrd  = zeros(n,1);           % row in the order pool this robot is serving
myT    = zeros(n,1);           % that order's arrival time (kept after it leaves the pool)
alive  = true(n,1);

% ---- Order pool: open orders waiting at random pick cells
nOpen   = max(opts.nOpen, n + 5);
ordCell = zeros(0,2);  ordT = zeros(0,1);  ordBy = zeros(0,1);   % cell, arrival time, robot (0 = free)
for k = 1:nOpen, addOrder(0); end
for i = 1:n, takeOrder(i); end

waited = zeros(n,1);  waits = 0;  moving = 0;  fails = 0;  empty = 0;
delivT = [];  leadT = [];
traj = zeros(opts.T + 1, n, 2);  traj(1,:,:) = reshape(pos, 1, n, 2);

t = 0;
while t < opts.T
    % ================= DISRUPTIONS (step 8) =================
    for e = find(~evDone & [opts.events.t] <= t)
        evDone(e) = true;
        ev = opts.events(e);
        switch ev.type
            case 'close', closed(idx(ev.arg)) = true;
            case 'open',  closed(idx(ev.arg)) = false;
            case 'kill',  killRobots(ev.arg);
        end
        relocateOrders();
    end

    % ================= RE-ASSIGN orders (optimal policy only) ===============
    if strcmp(opts.alloc, 'optimal'), reassign(); end

    % ================= PLAN the next window for every robot =================
    busy = phase == 2 | phase == 4 | ~alive;   % broken robots also stay put
    order = sortrows([~busy, -waited, rand(n,1), (1:n)']);
    order = order(:,4)';
    for attempt = 1:4
        occ = zeros(Nc, W1, 'int16');
        if attempt < 4
            occ(idx(pos), 1) = 1:n;                 % everyone holds their cell now
        else
            % Last resort (gridlock): everyone holds their cell for the WHOLE
            % window, and only releases it when it plans its own move. Nobody can
            % be boxed in any more, so this round is guaranteed collision-free.
            occ(idx(pos), :) = repmat(int16(1:n)', 1, W1);
        end
        paths = cell(n,1);  failed = [];
        for i = order
            if attempt == 4
                hold = occ(idx(pos(i,:)), :);  hold(hold == i) = 0;  occ(idx(pos(i,:)), :) = hold;
            end
            if busy(i)
                P = repmat(pos(i,:), W1, 1);        % picking/packing: stay
            else
                Gi = gridFor(i);
                P = window_astar(Gi, pos(i,:), target(i,:), occ, i, dist_map(Gi, target(i,:)));
            end
            if isempty(P) || any(~ismember(occ(sub2ind(size(occ), idx(P), (1:W1)')), [0 i]))
                failed(end+1) = i;  %#ok<AGROW>     % boxed in by higher-priority robots
                P = repmat(pos(i,:), W1, 1);
            end
            occ(sub2ind(size(occ), idx(P), (1:W1)')) = i;
            paths{i} = P;
        end
        if isempty(failed), break; end
        % Give the boxed-in robots top priority and plan the round again
        fails = fails + numel(failed);
        order = [failed, setdiff(order, failed, 'stable')];
    end
    % ================= EXECUTE the first few steps =================
    for s = 2:min(opts.replan + 1, W1)
        if t >= opts.T, break; end
        t = t + 1;
        for i = find(alive)'
            newPos = paths{i}(s,:);
            if ~busy(i)
                if isequal(newPos, pos(i,:)) && ~isequal(pos(i,:), target(i,:))
                    waited(i) = waited(i) + 1;  waits = waits + 1;
                else
                    waited(i) = 0;  moving = moving + 1;
                    if phase(i) == 1, empty = empty + 1; end
                end
            end
            pos(i,:) = newPos;
            % job progress
            switch phase(i)
                case 1
                    if isequal(pos(i,:), target(i,:))
                        phase(i) = 2;  dwell(i) = opts.pickTime;
                        removeOrder(myOrd(i));  myOrd(i) = 0;   % order picked: leaves the pool
                        addOrder(t);                            % and a new one arrives
                    end
                case 3, if isequal(pos(i,:), target(i,:)), phase(i) = 4; dwell(i) = opts.dropTime; end
            end
            if phase(i) == 2 || phase(i) == 4
                dwell(i) = dwell(i) - 1;
                if dwell(i) <= 0
                    if phase(i) == 2
                        phase(i) = 3;  target(i,:) = chooseStation(i);
                    else
                        delivT(end+1) = t;  leadT(end+1) = t - myT(i); %#ok<AGROW>
                        phase(i) = 1;  takeOrder(i);
                    end
                end
            end
        end
        traj(t+1,:,:) = reshape(pos, 1, n, 2);
    end
end

% ================= Results =================
P = cell(n,1);
for i = 1:n, P{i} = squeeze(traj(1:t+1, i, :)); end
C = count_conflicts(P);
keep = delivT > opts.warmup;
R.deliveries = nnz(keep);
R.leadTime   = mean(leadT(keep));
R.emptyFrac  = empty / max(moving, 1);
R.perHour    = R.deliveries / ((opts.T - opts.warmup) / 3600);
R.collisions = C.total;
R.waitFrac   = waits / max(waits + moving, 1);
R.planFails  = fails;
R.traj       = P;
R.n          = n;
R.delivT     = delivT;
R.lost       = lost;
R.alive      = nnz(alive);

    % ======================= disruption helpers (step 8) ====================
    function Gi = gridFor(i)
        % The map robot i plans on. Closed aisles are walls, except for robots
        % that were already inside when it closed (they may drive out).
        Gi = Gbase | dead;
        if ~closed(pos(i,1), pos(i,2)), Gi = Gi | closed; end
    end

    function killRobots(k)
        % k moving robots break down: the ones nearest the middle of the
        % warehouse (worst case: they block busy aisles), never on a station.
        cand = find(alive & (phase == 1 | phase == 3) & ...
                    ~ismember(pos, [W.drops; W.chargers], 'rows'));
        [~, o] = sort(hypot(pos(cand,1) - nr/2, pos(cand,2) - nc/2));
        for v = cand(o(1:min(k, numel(o))))'
            alive(v) = false;
            dead(pos(v,1), pos(v,2)) = true;
            if phase(v) == 1
                ordBy(myOrd(v)) = 0;              % order goes back to the pool
            else
                lost = lost + 1;                  % it was carrying the order
            end
            myOrd(v) = 0;  phase(v) = 0;  target(v,:) = pos(v,:);
        end
    end

    function relocateOrders()
        % Orders whose pick cell is now blocked are cancelled and re-issued
        % elsewhere; robots heading to them pick a new order.
        Gout = Gbase | dead | closed;
        for k = numel(ordT):-1:1
            if Gout(ordCell(k,1), ordCell(k,2))
                i = ordBy(k);
                removeOrder(k);  addOrder(t);
                if i > 0, myOrd(i) = 0; takeOrder(i); end
            end
        end
    end

    function d = distTo(goal, i)
        % Walking distance from robot i to a goal (large number if unreachable)
        Gi = gridFor(i);
        D = dist_map(Gi, goal);  d = D(idx(pos(i,:)));
        if ~isfinite(d), d = 1e5; end
    end

    % ======================= order / station helpers =======================
    function addOrder(tNow)
        % New order at a random pick cell that has no open order and no robot on it
        busyCells = [ordCell; pos(phase == 2, :)];
        free = setdiff(W.picks, busyCells, 'rows');
        blocked = Gbase | dead | closed;
        free(blocked(idx(free)), :) = [];               % no orders in closed/blocked cells
        ordCell(end+1,:) = free(randi(size(free,1)), :);
        ordT(end+1,1) = tNow;  ordBy(end+1,1) = 0;
    end

    function removeOrder(k)
        ordCell(k,:) = [];  ordT(k) = [];  ordBy(k) = [];
        myOrd(myOrd > k) = myOrd(myOrd > k) - 1;      % rows above k shift down
    end

    function takeOrder(i)
        free = find(ordBy == 0);
        switch opts.alloc
            case 'random'                                % any open order
                k = free(randi(numel(free)));
            case 'fifo'                                  % oldest open order
                [~, j] = min(ordT(free));  k = free(j);
            otherwise                                    % greedy / optimal: nearest
                d = zeros(numel(free),1);
                for j = 1:numel(free), d(j) = distTo(ordCell(free(j),:), i); end
                [~, j] = min(d);  k = free(j);
        end
        ordBy(k) = i;  myOrd(i) = k;  myT(i) = ordT(k);  target(i,:) = ordCell(k,:);
    end

    function s = chooseStation(i)
        nS = size(W.drops,1);
        switch opts.alloc
            case {'random', 'fifo'}
                s = W.drops(randi(nS), :);
            case 'greedy'                                % nearest station
                d = zeros(nS,1);
                for j = 1:nS, d(j) = distTo(W.drops(j,:), i); end
                [~, j] = min(d);  s = W.drops(j,:);
            case 'optimal'                               % distance + expected queue
                cost = zeros(nS,1);
                for j = 1:nS
                    queue = nnz((phase == 3 | phase == 4) & ismember(target, W.drops(j,:), 'rows'));
                    cost(j) = distTo(W.drops(j,:), i) + queue * opts.dropTime;
                end
                [~, j] = min(cost);  s = W.drops(j,:);
        end
    end

    function reassign()
        % Robots still driving to a pick can swap orders. Match them to all
        % un-picked orders to minimise total distance (Hungarian algorithm).
        r = find(phase == 1);
        if numel(r) < 2, return; end
        cand = find(ordBy == 0 | ismember(ordBy, r));
        C = zeros(numel(r), numel(cand));
        inside = closed(idx(pos(r,:)));                  % robots still inside a closed aisle
        for j = 1:numel(cand)
            D = dist_map(Gbase | dead | closed, ordCell(cand(j),:));
            C(:,j) = D(idx(pos(r,:)));
            if any(inside)
                D = dist_map(Gbase | dead, ordCell(cand(j),:));
                C(inside,j) = D(idx(pos(r(inside),:)));
            end
        end
        C(~isfinite(C)) = 1e5;
        % Small bonus for keeping the current order, so robots don't flip back
        % and forth between two equally good orders.
        for a = 1:numel(r), C(a, cand == myOrd(r(a))) = C(a, cand == myOrd(r(a))) - 0.5; end
        M = matchpairs(C, 1e6);                          % every robot gets one order
        ordBy(cand) = 0;
        for a = 1:size(M,1)
            i = r(M(a,1));  k = cand(M(a,2));
            ordBy(k) = i;  myOrd(i) = k;  myT(i) = ordT(k);  target(i,:) = ordCell(k,:);
        end
    end
end
