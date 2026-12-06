function [starts, picks, drops] = random_tasks(W, n)
%RANDOM_TASKS Random start / pick / drop cells for n robots.
%   Starts: the chargers first, then random free cells in the open area at
%   the bottom of the warehouse (so we can test more robots than chargers).
%   Every robot gets a different start and a different pick cell.
%   Drops are random packing stations (several robots may share one).

% Candidate start cells: chargers + free cells in rows 20-23
[rr, cc] = find(~W.grid(20:23, :));
openArea = [rr + 19, cc];
openArea = setdiff(openArea, W.chargers, 'rows');
openArea = setdiff(openArea, W.drops,    'rows');
openArea = openArea(randperm(size(openArea,1)), :);
candidates = [W.chargers(randperm(size(W.chargers,1)), :); openArea];
assert(n <= size(candidates,1), 'Too many robots for this warehouse.');
starts = candidates(1:n, :);

picks = W.picks(randperm(size(W.picks,1), n), :);
drops = W.drops(randi(size(W.drops,1), n, 1), :);
end
