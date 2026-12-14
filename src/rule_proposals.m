function P = rule_proposals(W, D)
%RULE_PROPOSALS A simple non-AI baseline, so we can tell if the LLM adds anything.
%   Classic operations rules of thumb:
%     1. Cut a cross-aisle through each shelf block at the column nearest the
%        worst waiting hotspot (shorter detours, fewer head-on meetings).
%     2. Add a packing station next to the busiest one (split its queue).
%     3. Both together.
%     4. Two extra stations next to the two busiest ones - same budget as the
%        LLM's two-station ideas, so the comparison is fair.
G = W.grid;  [nr, ~] = size(G);
P = struct('source', {}, 'name', {}, 'rationale', {}, 'actions', {}, 'parseError', {});

% 1. cross-aisle: shelf columns per block, choose the column nearest the hotspot
hc = D.hotspots(1,2);
shelfCols = find(any(G(2:nr-1, 2:end-1), 1)) + 1;        % columns that contain shelves
blocks = splitRuns(shelfCols);
cells = [];
for b = 1:numel(blocks)
    cols = blocks{b};
    [~, j] = min(abs(cols - hc));
    if hc < cols(1) || hc > cols(end), j = round(numel(cols)/2); end   % hotspot not above this block
    c = cols(j);
    rows = find(G(2:nr-1, c)) + 1;
    cells = [cells; rows repmat(c, numel(rows), 1)]; %#ok<AGROW>
end
cells = cells(1:min(20, size(cells,1)), :);
a1 = {struct('type', 'open_cells', 'cells', cells)};
P(end+1) = struct('source', 'rules', 'name', 'Cross-aisle near the worst hotspot', ...
    'rationale', 'Rule of thumb: cut through shelf blocks where robots queue.', 'actions', {a1}, 'parseError', '');

% 2. extra stations beside the busiest ones (nearest legal free cell)
[~, order] = sort(D.stationLoad, 'descend');
added = W.drops;  a2 = {};
for j = order(1:min(2, numel(order)))'
    s = W.drops(j,:);
    % the nearest legal free cell to the busy station
    [fr, fc] = find(~G);  cand = [fr fc];
    [~, o] = sort(sum(abs(cand - s), 2) + 0.01*abs(cand(:,2) - s(2)) + 0.001*(cand(:,1) < s(1)));  % same column, then below
    for t = cand(o,:)'
        t = t';
        if min(sum(abs(added - t), 2)) >= 3 && ~ismember(t, [W.picks; W.chargers], 'rows')
            a2{end+1} = struct('type', 'add_station', 'cell', t); %#ok<AGROW>
            added(end+1,:) = t; %#ok<AGROW>
            break;
        end
    end
end
if ~isempty(a2)
    P(end+1) = struct('source', 'rules', 'name', 'Extra station by the busiest one', ...
        'rationale', 'Rule of thumb: split the longest queue.', 'actions', {a2(1)}, 'parseError', '');
    P(end+1) = struct('source', 'rules', 'name', 'Cross-aisle + extra station', ...
        'rationale', 'Both rules together.', 'actions', {[a1 a2(1)]}, 'parseError', '');
end
if numel(a2) == 2      % same station budget as a typical LLM proposal: a fair comparison
    P(end+1) = struct('source', 'rules', 'name', 'Two extra stations by the busiest ones', ...
        'rationale', 'Rule of thumb, two-station budget.', 'actions', {a2}, 'parseError', '');
end
end

function runs = splitRuns(v)
    runs = {};  st = 1;
    for k = 2:numel(v)+1
        if k > numel(v) || v(k) ~= v(k-1) + 1, runs{end+1} = v(st:k-1); st = k; end %#ok<AGROW>
    end
end
