function P = parse_proposals(txt, source)
%PARSE_PROPOSALS Turn the LLM's JSON reply into a list of proposals.
%   Tolerates ```json fences and text around the JSON. Anything that is not
%   valid JSON in the expected shape becomes a proposal with an error, so it
%   is reported (and rejected) instead of crashing the run.
P = struct('source', {}, 'name', {}, 'rationale', {}, 'actions', {}, 'parseError', {});
i1 = find(txt == '{', 1);  i2 = find(txt == '}', 1, 'last');
if isempty(i1) || isempty(i2)
    P(1) = struct('source', source, 'name', '(unreadable reply)', 'rationale', '', ...
                  'actions', {{}}, 'parseError', 'no JSON object in the reply');
    return;
end
try
    J = jsondecode(txt(i1:i2));
    L = J.proposals;
    if isstruct(L), L = num2cell(L); end
    for k = 1:numel(L)
        q = L{k};
        a = {};
        if isfield(q, 'actions'), a = q.actions; if isstruct(a), a = num2cell(a); end, end
        P(end+1) = struct('source', source, 'name', getf(q, 'name', sprintf('proposal %d', k)), ...
                          'rationale', getf(q, 'rationale', ''), 'actions', {a(:)'}, 'parseError', ''); %#ok<AGROW>
    end
catch err
    P(1) = struct('source', source, 'name', '(invalid JSON)', 'rationale', '', ...
                  'actions', {{}}, 'parseError', err.message);
end
end

function v = getf(s, f, d)
    if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end
