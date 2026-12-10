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
%     go to a random pick cell -> pick (opts.pickTime s) -> go to a random packing
%     station -> drop (opts.dropTime s) -> new job.  1 cell = 1 m, speed 1 m/s.
%
%   R.deliveries   orders delivered after the warm-up
%   R.perHour      throughput, orders per hour
%   R.collisions   vertex + swap conflicts in the executed motion (should be 0)
%   R.waitFrac     share of robot-time spent waiting for traffic
%   R.planFails    times a robot was boxed in and the round was re-planned
%   R.traj         {n x 1} executed [row col] per second (for animation/checks)

def = struct('T', 600, 'warmup', 60, 'window', 16, 'replan', 3, ...
             'pickTime', 3, 'dropTime', 3, 'seed', 1);
if nargin < 3, opts = struct(); end
f = fieldnames(def);
for i = 1:numel(f), if ~isfield(opts, f{i}), opts.(f{i}) = def.(f{i}); end, end
rng(opts.seed);

G = W.grid;  [nr, nc] = size(G);  Nc = nr * nc;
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
for i = 1:n, target(i,:) = newPick(i); end

waited = zeros(n,1);  waits = 0;  moving = 0;  fails = 0;
delivT = [];
traj = zeros(opts.T + 1, n, 2);  traj(1,:,:) = reshape(pos, 1, n, 2);

t = 0;
while t < opts.T
    % ================= PLAN the next window for every robot =================
    busy = phase == 2 | phase == 4;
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
                P = window_astar(G, pos(i,:), target(i,:), occ, i, dist_map(G, target(i,:)));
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
        for i = 1:n
            newPos = paths{i}(s,:);
            if ~busy(i)
                if isequal(newPos, pos(i,:)) && ~isequal(pos(i,:), target(i,:))
                    waited(i) = waited(i) + 1;  waits = waits + 1;
                else
                    waited(i) = 0;  moving = moving + 1;
                end
            end
            pos(i,:) = newPos;
            % job progress
            switch phase(i)
                case 1, if isequal(pos(i,:), target(i,:)), phase(i) = 2; dwell(i) = opts.pickTime; end
                case 3, if isequal(pos(i,:), target(i,:)), phase(i) = 4; dwell(i) = opts.dropTime; end
            end
            if phase(i) == 2 || phase(i) == 4
                dwell(i) = dwell(i) - 1;
                if dwell(i) <= 0
                    if phase(i) == 2
                        phase(i) = 3;  target(i,:) = W.drops(randi(size(W.drops,1)), :);
                    else
                        phase(i) = 1;  target(i,:) = newPick(i);  delivT(end+1) = t; %#ok<AGROW>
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
R.deliveries = nnz(delivT > opts.warmup);
R.perHour    = R.deliveries / ((opts.T - opts.warmup) / 3600);
R.collisions = C.total;
R.waitFrac   = waits / max(waits + moving, 1);
R.planFails  = fails;
R.traj       = P;
R.n          = n;

    function p = newPick(i)
        % Random pick cell that no other robot is heading to or standing on
        taken = [target(setdiff(1:n, i), :); pos(setdiff(1:n, i), :)];
        free  = setdiff(W.picks, taken, 'rows');
        p = free(randi(size(free,1)), :);
    end
end
