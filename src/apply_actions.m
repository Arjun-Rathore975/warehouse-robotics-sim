function [W, ok, why, info] = apply_actions(W0, actions)
%APPLY_ACTIONS Apply a proposed layout change - but only if it passes the guardrails.
%   [W, ok, why, info] = apply_actions(W0, actions)
%
%   The AI analyst (or the rule-based baseline) may only change the layout
%   through these actions:
%     open_cells    {"type":"open_cells", "cells":[[r,c],...]}   shelf -> aisle
%     add_station   {"type":"add_station", "cell":[r,c]}          new packing station
%     move_station  {"type":"move_station", "from":[r,c], "to":[r,c]}
%
%   Guardrails (deterministic - the LLM cannot talk its way past them):
%     * at most 3 actions; only the actions above; coordinates inside the walls
%     * open_cells may only remove shelf cells, at most 20 per proposal
%     * stations: on a free cell, not on a pick cell or charger, at least 3
%       cells from any other station, at most 6 stations in total
%     * afterwards every pick cell, station and charger must still be reachable
%     * at least 80% of the original pick faces (= storage) must remain
%   ok = false -> W is the unchanged W0 and `why` says which rule was broken.
%   info.opened, info.picksLost, info.picksLostPct describe the cost.

W = W0;  ok = false;  why = '';
info = struct('opened', 0, 'picksLost', 0, 'picksLostPct', 0);
G = W0.grid;  [nr, nc] = size(G);
drops = W0.drops;

if isstruct(actions), actions = num2cell(actions); end
if isempty(actions),        why = 'no actions';               return; end
if numel(actions) > 3,      why = 'more than 3 actions';      return; end

inside = @(p) isnumeric(p) && numel(p) == 2 && all(p == round(p)) && ...
              p(1) >= 2 && p(1) <= nr-1 && p(2) >= 2 && p(2) <= nc-1;
isShelf = @(Gx, p) Gx(p(1), p(2));                % interior blocked cell = shelf

opened = 0;
for k = 1:numel(actions)
    a = actions{k};
    if ~isstruct(a) || ~isfield(a, 'type'), why = sprintf('action %d has no type', k); return; end
    switch a.type
        case 'open_cells'
            if ~isfield(a, 'cells'), why = 'open_cells without cells'; return; end
            C = a.cells;
            if isvector(C) && numel(C) == 2, C = C(:)'; end
            for j = 1:size(C, 1)
                p = C(j,:);
                if ~inside(p),        why = sprintf('cell (%g,%g) is outside the warehouse', p); return; end
                if ~isShelf(G, p),    why = sprintf('cell (%d,%d) is not a shelf', p); return; end
                G(p(1), p(2)) = false;  opened = opened + 1;
            end
            if opened > 20, why = sprintf('opens %d shelf cells (limit 20)', opened); return; end
        case {'add_station', 'move_station'}
            if strcmp(a.type, 'add_station')
                if ~isfield(a, 'cell'), why = 'add_station without cell'; return; end
                to = a.cell(:)';
            else
                if ~isfield(a, 'from') || ~isfield(a, 'to'), why = 'move_station needs from and to'; return; end
                fr = a.from(:)';  to = a.to(:)';
                i = find(ismember(drops, fr, 'rows'), 1);
                if isempty(i), why = sprintf('(%g,%g) is not a packing station', fr); return; end
                drops(i,:) = [];
            end
            if ~inside(to),        why = sprintf('station (%g,%g) is outside the warehouse', to); return; end
            if G(to(1), to(2)),    why = sprintf('station (%d,%d) is inside a shelf', to); return; end
            if ismember(to, [W0.picks; W0.chargers], 'rows')
                why = sprintf('station (%d,%d) is on a pick cell or charger', to); return;
            end
            if ~isempty(drops) && min(sum(abs(drops - to), 2)) < 3
                why = sprintf('station (%d,%d) is closer than 3 cells to another station', to); return;
            end
            drops(end+1,:) = to; %#ok<AGROW>
            if size(drops, 1) > 6, why = 'more than 6 packing stations'; return; end
        otherwise
            why = sprintf('unknown action "%s"', a.type);  return;
    end
end

% Pick cells: free cells with a shelf directly above or below (same rule as
% make_warehouse), so opening shelf cells removes the pick faces next to them.
picks = recompute_picks(G);
W.grid = G;  W.picks = picks;  W.drops = drops;

% Everything must still be reachable
need = [W.picks; W.drops; W.chargers];
if any(G(sub2ind(size(G), need(:,1), need(:,2))))
    W = W0; why = 'a pick cell, station or charger ended up blocked'; return;
end
D = dist_map(G, W.chargers(1,:));
if any(isinf(D(sub2ind(size(G), need(:,1), need(:,2)))))
    W = W0; why = 'part of the warehouse became unreachable'; return;
end

info.opened = opened;
info.picksLost = size(W0.picks, 1) - size(picks, 1);
info.picksLostPct = 100 * info.picksLost / size(W0.picks, 1);
if size(picks, 1) < 0.8 * size(W0.picks, 1)
    W = W0; why = sprintf('removes %.0f%% of storage (limit 20%%)', info.picksLostPct); return;
end
ok = true;  why = 'passed';
end

function P = recompute_picks(G)
    [nr, nc] = size(G);
    shelf = G;  shelf([1 nr], :) = false;  shelf(:, [1 nc]) = false;
    up   = [false(1, nc); shelf(1:end-1, :)];    % shelf directly above
    down = [shelf(2:end, :); false(1, nc)];      % shelf directly below
    [r, c] = find(~G & (up | down));
    P = sortrows([r c]);
end
