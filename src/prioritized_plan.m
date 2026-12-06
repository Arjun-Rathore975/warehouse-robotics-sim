function [paths, R] = prioritized_plan(W, starts, picks, drops, Tmax)
%PRIORITIZED_PLAN Plan all robots one at a time with a shared reservation table.
%   Robot 1 plans first and reserves its cells in space-time. Robot 2 plans
%   around robot 1, robot 3 around robots 1-2, and so on (Cooperative A*,
%   Silver 2005). Each robot's job is start -> pick -> drop.
%
%   paths{i}   [K x 2] cells per timestep from t = 1 ([] if robot i failed)
%   R.failed   ids of robots that found no conflict-free path within Tmax
%   R.waits    total wait actions across the fleet
%   R.expanded total states expanded (search effort)

if nargin < 5, Tmax = 300; end
G = W.grid;
[nr, nc] = size(G);
n = size(starts, 1);
occ = zeros(nr * nc, Tmax, 'int16');      % the reservation table

% Every robot is physically sitting on its start cell at t = 1
startIdx = sub2ind([nr nc], starts(:,1), starts(:,2));
occ(startIdx, 1) = 1:n;

paths = cell(n, 1);
R.failed = [];  R.waits = 0;  R.expanded = 0;
for i = 1:n
    [leg1, a] = st_astar(G, starts(i,:), picks(i,:), 1, occ, i);
    if isempty(leg1), R.failed(end+1) = i; continue; end
    [leg2, b] = st_astar(G, picks(i,:), drops(i,:), a.arrival, occ, i);
    if isempty(leg2), R.failed(end+1) = i; continue; end

    P = [leg1; leg2(2:end,:)];
    paths{i} = P;
    R.waits    = R.waits + a.waits + b.waits;
    R.expanded = R.expanded + a.expanded + b.expanded;

    % Reserve this robot's cells: occ(cell at time t, t) = i
    idx = sub2ind([nr nc], P(:,1), P(:,2));
    occ(sub2ind(size(occ), idx, (1:numel(idx))')) = i;
end
end
