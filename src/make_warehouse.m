function W = make_warehouse()
%MAKE_WAREHOUSE Build the warehouse grid used by every other script.
%   W = make_warehouse() returns a struct with:
%     W.grid     logical [rows x cols], true = blocked (wall/shelf), false = free
%     W.picks    [N x 2] (row,col) cells next to shelves where robots pick items
%     W.drops    [M x 2] (row,col) packing stations where robots drop items
%     W.chargers [K x 2] (row,col) charging docks (also the robots' home cells)
%     W.cellSize metres per cell
%
%   Convention: every location is [row col]. Row 1 is the TOP of the plot.
%   Plain MATLAB only - no toolboxes needed.

nr = 25;              % rows (y)
nc = 40;              % columns (x)
W.cellSize = 1.0;     % 1 m per cell (a typical warehouse robot is ~0.8 m wide)

G = false(nr, nc);

% --- Outer walls -------------------------------------------------------
G([1 nr], :) = true;
G(:, [1 nc]) = true;

% --- Shelf blocks: 4 rows of shelves x 2 columns, 2 cells thick ---------
% Gaps between them are the aisles robots drive in.
shelfRows = [4 5; 8 9; 12 13; 16 17];   % [firstRow lastRow] of each shelf row
shelfCols = [6 15; 18 27];              % [firstCol lastCol] of each shelf block
picks = [];
for i = 1:size(shelfRows, 1)
    for j = 1:size(shelfCols, 1)
        r1 = shelfRows(i,1); r2 = shelfRows(i,2);
        c1 = shelfCols(j,1); c2 = shelfCols(j,2);
        G(r1:r2, c1:c2) = true;
        % Pick cells: the free aisle cell directly above and below each shelf column
        cols = (c1:c2)';
        picks = [picks; repmat(r1-1, numel(cols), 1) cols; ...
                        repmat(r2+1, numel(cols), 1) cols]; %#ok<AGROW>
    end
end
W.picks = unique(picks, 'rows');

% --- Packing (drop-off) stations along the right wall -------------------
W.drops = [5 38; 10 38; 15 38; 20 38];

% --- Charging docks along the bottom (robot home positions) -------------
W.chargers = [22 4; 22 7; 22 10; 22 13; 22 16; 22 19];

W.grid = G;

% --- Sanity check: every special cell must be free ----------------------
allCells = [W.picks; W.drops; W.chargers];
idx = sub2ind(size(G), allCells(:,1), allCells(:,2));
assert(~any(G(idx)), 'A pick/drop/charger cell is inside a wall or shelf.');
end
