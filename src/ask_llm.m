function txt = ask_llm(sys, usr)
%ASK_LLM Send the prompt to any OpenAI-compatible chat API (Gemini, OpenAI, Groq...).
%   Settings come from environment variables, so the API key never ends up
%   in a file that gets pushed to GitHub. In MATLAB, once per session:
%     setenv('LLM_API_KEY',  'your-key')
%     setenv('LLM_BASE_URL', 'https://generativelanguage.googleapis.com/v1beta/openai')  % Gemini
%     setenv('LLM_MODEL',    'a model name from your provider')
key  = getenv('LLM_API_KEY');
base = getenv('LLM_BASE_URL');
mdl  = getenv('LLM_MODEL');
assert(~isempty(key) && ~isempty(base) && ~isempty(mdl), ...
       'Set LLM_API_KEY, LLM_BASE_URL and LLM_MODEL first (see help ask_llm).');
body = struct('model', mdl, 'temperature', 0.2, ...
              'messages', {{struct('role','system','content',sys), ...
                            struct('role','user','content',usr)}});
o = weboptions('MediaType', 'application/json', 'Timeout', 180, ...
               'HeaderFields', {'Authorization', ['Bearer ' key]});
resp = webwrite([regexprep(base, '/$', '') '/chat/completions'], body, o);
if iscell(resp.choices), c = resp.choices{1}; else, c = resp.choices(1); end
txt = c.message.content;
end
