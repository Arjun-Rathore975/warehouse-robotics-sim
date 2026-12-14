function [sys, usr] = build_prompt(W, D, n)
%BUILD_PROMPT The instructions + evidence the AI analyst gets.
%   It sees what a human operations analyst would see: the layout, where
%   robots stand waiting, how busy each packing station is, and the rules.
sys = strjoin({
'You are an operations analyst for an automated warehouse. Robots fetch items'
'from pick faces next to shelves and carry them to packing stations. You may'
'propose layout changes. Every proposal is checked by deterministic guardrails'
'and then tested in a simulator over several random seeds; only changes that'
'measurably increase orders per hour are accepted, so be specific and evidence-based.'
''
'Allowed actions (at most 3 per proposal):'
'  {"type":"open_cells","cells":[[row,col],...]}   turn shelf cells (#) into aisle'
'  {"type":"add_station","cell":[row,col]}         add a packing station'
'  {"type":"move_station","from":[row,col],"to":[row,col]}'
'Rules: open_cells may only remove shelf cells, max 20 cells per proposal.'
'Stations must be on a free cell (.), not on a pick face (P) or charger (C),'
'at least 3 cells (Manhattan) from other stations, max 6 stations in total.'
'At least 80% of pick faces (storage) must remain. Everything must stay reachable.'
'Rows and columns start at 1; row 1 is the top wall.'
''
'Reply with JSON only, no other text, in exactly this form:'
'{"proposals":[{"name":"short name","rationale":"one or two sentences citing the evidence",'
'"actions":[...]}]}'
'Give 2 to 4 proposals, from the most to the least promising.'
}, newline);

hs = D.hotspots;
hsTxt = cell(size(hs,1),1);
for k = 1:size(hs,1)
    hsTxt{k} = sprintf('  %d: row %d, col %d - %d robot-seconds of waiting per run', k, hs(k,1), hs(k,2), hs(k,3));
end
stTxt = cell(size(W.drops,1),1);
for j = 1:size(W.drops,1)
    stTxt{j} = sprintf('  station at row %d, col %d: %.0f robot-seconds per hour at or next to it', ...
                       W.drops(j,1), W.drops(j,2), D.stationLoad(j));
end
usr = strjoin([
  {sprintf('Fleet: %d robots, optimal order allocation, 10 s packing time per order.', n)
   sprintf('Current throughput: %.0f +/- %.0f orders/hour; robots spend %.0f%% of their time waiting.', ...
           mean(D.perHour), std(D.perHour), 100*mean(D.waitFrac))
   ''
   'Map (# shelf or wall, P pick face, D packing station, C charger, . aisle,'
   '1-8 = where robots wait the most, 1 = worst):'
   D.map
   ''
   'Waiting hotspots:'}
  hsTxt
  {''; 'Packing station load:'}
  stTxt
  {''; 'Propose layout changes that would increase orders per hour.'}], newline);
end
