function tests = test_warehouse
%TEST_WAREHOUSE Automatic checks for the warehouse planner and simulator.
%   Run them all with:   runtests('tests')
%   GitHub Actions runs them on every push (.github/workflows/ci.yml).
%   No test calls an LLM: the AI analyst's guardrails are tested with fixed inputs.
%
%   Each test checks one promise the project makes, e.g. "A* returns the
%   shortest path", "planned robots never collide", "robots never drive
%   into a closed aisle". If a future change breaks one, CI goes red.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
    here = fileparts(mfilename('fullpath'));
    addpath(fullfile(here, '..', 'src'));
    tc.TestData.W = make_warehouse();
end

%% ---------------- Warehouse layout ----------------

function testLayoutIsValid(tc)
    W = tc.TestData.W;
    G = W.grid;
    verifySize(tc, G, [25 40]);
    verifyTrue(tc, all(G(1,:)) && all(G(end,:)) && all(G(:,1)) && all(G(:,end)), ...
        'The outer wall must be closed');
    % every station must be on a free cell
    for S = {W.picks, W.drops, W.chargers}
        s = S{1};
        verifyFalse(tc, any(G(sub2ind(size(G), s(:,1), s(:,2)))), ...
            'A pick/drop/charger cell is inside a shelf or wall');
    end
    % every pick cell must touch a shelf (that's where the items are)
    nb = [-1 0; 1 0; 0 -1; 0 1];
    for k = 1:size(W.picks, 1)
        p = W.picks(k,:) + nb;
        verifyTrue(tc, any(G(sub2ind(size(G), p(:,1), p(:,2)))), ...
            sprintf('Pick cell (%d,%d) is not next to a shelf', W.picks(k,:)));
    end
end

function testEveryStationReachable(tc)
    W = tc.TestData.W;
    D = dist_map(W.grid, W.drops(1,:));
    all3 = [W.picks; W.drops; W.chargers];
    verifyTrue(tc, all(isfinite(D(sub2ind(size(W.grid), all3(:,1), all3(:,2))))), ...
        'Some station cannot be reached from packing station 1');
end

%% ---------------- Single-robot path planning ----------------

function testAstarIsShortestAndValid(tc)
    W = tc.TestData.W;  G = W.grid;
    rng(1);
    free = find(~G);
    for trial = 1:20
        [r1, c1] = ind2sub(size(G), free(randi(numel(free))));
        [r2, c2] = ind2sub(size(G), free(randi(numel(free))));
        [path, info] = astar_grid(G, [r1 c1], [r2 c2]);
        % starts and ends in the right place
        verifyEqual(tc, path(1,:), [r1 c1]);
        verifyEqual(tc, path(end,:), [r2 c2]);
        % every step moves exactly one cell, never through a shelf
        verifyTrue(tc, all(sum(abs(diff(path, 1, 1)), 2) == 1), 'Path jumps or stalls');
        verifyFalse(tc, any(G(sub2ind(size(G), path(:,1), path(:,2)))), 'Path crosses a shelf');
        % same length as the true shortest distance (BFS)...
        D = dist_map(G, [r2 c2]);
        verifyEqual(tc, info.cost, D(sub2ind(size(G), r1, c1)));
        % ...and the same as Dijkstra (A* without the heuristic)
        [~, infoD] = astar_grid(G, [r1 c1], [r2 c2], false);
        verifyEqual(tc, info.cost, infoD.cost);
        verifyLessThanOrEqual(tc, info.expanded, infoD.expanded, ...
            'A* should never search more than Dijkstra');
    end
end

function testAstarNoPath(tc)
    G = true(5);  G(2,2) = false;  G(4,4) = false;    % two separate free cells
    path = astar_grid(G, [2 2], [4 4]);
    verifyEmpty(tc, path);
end

%% ---------------- Collision detection ----------------

function testConflictVertex(tc)
    C = count_conflicts({[1 1; 1 2; 1 3], [1 3; 1 2; 2 2]});   % both at (1,2) at t = 2
    verifyEqual(tc, [C.vertex C.swap], [1 0]);
end

function testConflictSwap(tc)
    C = count_conflicts({[1 1; 1 2], [1 2; 1 1]});             % head-on swap
    verifyEqual(tc, [C.vertex C.swap], [0 1]);
end

function testConflictDisappearAtTarget(tc)
    C = count_conflicts({[1 1], [1 2; 1 1]});                  % robot 1 has docked
    verifyEqual(tc, C.total, 0);
end

%% ---------------- Space-time planning ----------------

function testSpaceTimeAstarWaits(tc)
    % one-cell-wide corridor; another robot holds the middle cell at t = 2
    G = true(3,5);  G(2,2:4) = false;
    occ = zeros(numel(G), 10, 'int16');
    occ(sub2ind(size(G), 2, 3), 2) = 2;
    [path, info] = st_astar(G, [2 2], [2 4], 1, occ, 1);
    verifyEqual(tc, path, [2 2; 2 2; 2 3; 2 4], 'Robot should wait one step, then go');
    verifyEqual(tc, info.arrival, 4);
end

function testPrioritizedPlanIsCollisionFree(tc)
    W = tc.TestData.W;
    for seed = 1:3
        rng(seed);
        [s, p, d] = random_tasks(W, 12);
        [paths, R] = prioritized_plan(W, s, p, d);
        verifyEmpty(tc, R.failed, 'A robot found no conflict-free plan');
        verifyEqual(tc, count_conflicts(paths).total, 0, ...
            sprintf('Collisions in the planned paths (seed %d)', seed));
        for i = 1:numel(paths)            % every robot visits its pick and its drop
            verifyTrue(tc, ismember(p(i,:), paths{i}, 'rows'), 'Robot skipped its pick');
            verifyEqual(tc, paths{i}(end,:), d(i,:), 'Robot did not end at its drop');
        end
    end
end

%% ---------------- Lifelong simulation ----------------

function testLifelongNoCollisions(tc)
    W = tc.TestData.W;
    for alloc = {'random', 'greedy', 'optimal'}
        R = lifelong_sim(W, 16, struct('T', 180, 'warmup', 30, 'seed', 1, 'alloc', alloc{1}));
        verifyEqual(tc, R.collisions, 0, ['Collisions with ' alloc{1} ' allocation']);
        verifyGreaterThan(tc, R.deliveries, 0, ['Nothing delivered with ' alloc{1}]);
    end
end

function testLifelongIsRepeatable(tc)
    W = tc.TestData.W;
    o = struct('T', 120, 'warmup', 30, 'seed', 7, 'alloc', 'optimal');
    R1 = lifelong_sim(W, 8, o);
    R2 = lifelong_sim(W, 8, o);
    verifyEqual(tc, R1.deliveries, R2.deliveries, 'Same seed must give the same result');
    verifyEqual(tc, R1.traj, R2.traj);
end

function testClosedAisleIsRespected(tc)
    W = tc.TestData.W;
    [r, c] = ndgrid(4:17, 16:17);  zone = [r(:) c(:)];
    o = struct('T', 240, 'warmup', 30, 'seed', 1, 'alloc', 'optimal');
    o.events = struct('t', {60, 180}, 'type', {'close', 'open'}, 'arg', {zone, zone});
    R = lifelong_sim(W, 16, o);
    verifyEqual(tc, R.collisions, 0);
    % while closed, no robot may ENTER the zone from outside (closure takes
    % effect at the next replan, so allow up to 3 s after t = 60)
    for i = 1:numel(R.traj)
        P = R.traj{i};                                  % row k = time k-1
        inZ = ismember(P, zone, 'rows');
        entered = find(~inZ(1:end-1) & inZ(2:end)) + 1;   % rows where it stepped in
        tEnter = entered - 1;
        verifyFalse(tc, any(tEnter > 63 & tEnter <= 180), ...
            sprintf('Robot %d drove into the closed aisle', i));
    end
end

function testBrokenRobotsStayPut(tc)
    W = tc.TestData.W;
    o = struct('T', 200, 'warmup', 30, 'seed', 2, 'alloc', 'optimal');
    o.events = struct('t', 60, 'type', 'kill', 'arg', 3);
    R = lifelong_sim(W, 16, o);
    verifyEqual(tc, R.alive, 13);
    verifyEqual(tc, R.collisions, 0);
    % exactly 3 robots never move again after the breakdown
    frozen = 0;
    for i = 1:numel(R.traj)
        P = R.traj{i}(62:end, :);
        if all(all(P == P(1,:))), frozen = frozen + 1; end
    end
    verifyGreaterThanOrEqual(tc, frozen, 3);
end

%% ---------------- Step 9: AI analyst guardrails ----------------

function testGuardrailsRejectBadProposals(tc)
    W = tc.TestData.W;
    bad = {
        {}                                                          % nothing
        {struct('type', 'teleport')}                                % unknown action
        {struct('type', 'add_station', 'cell', [4 10])}             % inside a shelf
        {struct('type', 'add_station', 'cell', [3 10])}             % on a pick face
        {struct('type', 'add_station', 'cell', [6 38])}             % too close to a station
        {struct('type', 'open_cells', 'cells', [3 10])}             % not a shelf
        {struct('type', 'move_station', 'from', [7 38], 'to', [24 38])}   % no station there
        {struct('type', 'open_cells', 'cells', [(4:5)' [1;1]])}     % outer wall
        };
    [r, c] = ndgrid(4:5, 6:16);                                     % 22 cells > limit
    bad{end+1} = {struct('type', 'open_cells', 'cells', [r(:) c(:)])};
    for k = 1:numel(bad)
        [W1, ok, why] = apply_actions(W, bad{k});
        verifyFalse(tc, ok, sprintf('Bad proposal %d was accepted', k));
        verifyEqual(tc, W1, W, 'A rejected proposal must not change the layout');
        verifyNotEmpty(tc, why);
    end
end

function testGuardrailsAcceptLegalChanges(tc)
    W = tc.TestData.W;
    [W1, ok] = apply_actions(W, {struct('type', 'add_station', 'cell', [24 38])});
    verifyTrue(tc, ok);
    verifyEqual(tc, size(W1.drops, 1), size(W.drops, 1) + 1);
    verifyEqual(tc, sortrows(W1.picks), sortrows(W.picks), 'Adding a station must not change storage');
    % cutting one shelf column (2 cells) removes exactly the 2 pick faces beside it
    [W2, ok, ~, info] = apply_actions(W, {struct('type', 'open_cells', 'cells', [4 10; 5 10])});
    verifyTrue(tc, ok);
    verifyEqual(tc, info.picksLost, 2);
    verifyFalse(tc, any(W2.grid(4:5, 10)));
end

function testLlmReplyParsing(tc)
    reply = ['Sure! ```json {"proposals":[{"name":"A","rationale":"r","actions":' ...
             '[{"type":"add_station","cell":[24,38]}]}]} ```'];
    P = parse_proposals(reply, 'LLM');
    verifyEqual(tc, numel(P), 1);
    verifyEmpty(tc, P(1).parseError);
    verifyEqual(tc, P(1).actions{1}.cell(:)', [24 38]);
    P = parse_proposals('I cannot help with that.', 'LLM');      % garbage is reported, not crashed on
    verifyNotEmpty(tc, P(1).parseError);
end
