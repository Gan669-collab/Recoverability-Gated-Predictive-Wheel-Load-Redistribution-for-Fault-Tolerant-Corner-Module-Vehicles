function result = paired_recovery(filename)
% Calculate the two-sided exact McNemar test from genuine seed-level outcomes.
% CSV columns: seed, p_asr_recovered, frozen_recovered. Use a numeric 0 or 1
% for each controller on every attempted seed, including incomplete runs.

data = readtable(filename, 'TextType', 'string', 'VariableNamingRule', 'preserve');
required = {'seed','p_asr_recovered','frozen_recovered'};
assert(all(ismember(required, data.Properties.VariableNames)), ...
    'Expected CSV columns: seed, p_asr_recovered, frozen_recovered.');
assert(height(data) == 50, 'The primary comparison used 50 attempted seeds.');
key = strtrim(string(data.seed));
assert(~any(ismissing(key)) && all(strlength(key) > 0) && ...
    numel(unique(key)) == height(data), 'Each seed must have one unique nonempty ID.');
if isnumeric(data.seed)
    assert(all(isfinite(data.seed)), 'Numeric seed IDs must be finite.');
end
p = data.p_asr_recovered;
f = data.frozen_recovered;
assert(isnumeric(p) && isnumeric(f) && all(ismember(p,[0 1])) && ...
    all(ismember(f,[0 1])), 'Recovery flags must be numeric 0 or 1.');

both = sum(p == 1 & f == 1);
pOnly = sum(p == 1 & f == 0);
fOnly = sum(p == 0 & f == 1);
neither = sum(p == 0 & f == 0);
discordant = pOnly + fOnly;
if discordant == 0
    exactP = 1;
else
    smaller = min(pOnly,fOnly);
    oneSided = betainc(0.5, discordant-smaller, smaller+1);
    exactP = min(1, 2*oneSided);
end
result = table(both,pOnly,fOnly,neither,exactP,'VariableNames', ...
    {'both_recovered','p_asr_only','frozen_only','neither_recovered','exact_two_sided_p'});
end
