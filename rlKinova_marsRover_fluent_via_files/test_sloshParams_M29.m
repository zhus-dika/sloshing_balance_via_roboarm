function test_sloshParams_M29()
%TEST_SLOSHPARAMS_M29 Check M29 parameters and ResetFcn stream behaviour.
% Run test_sloshParams_M29 from the folder containing the new sloshParams.m.
% Base MATLAB only. No Fluent, Simulink, or changes to the global RNG state.
here = fileparts(mfilename('fullpath'));
assert(strcmp(which('sloshParams'), fullfile(here,'sloshParams.m')), ...
    'Another sloshParams.m is active. Check which sloshParams -all.');
assert(nargin('sloshParams') == 3, 'The M28 reset would apply old ranges.');
s = RandStream('mt19937ar','Seed',11);
ref = RandStream('mt19937ar','Seed',11);
original = rng;
restore = onCleanup(@() rng(original)); %#ok<NASGU>
p0 = sloshParams();
expected = [1.681; 2.010; 0.014; 0.020; 0.0185; 0.0265; 0.369; 0.2644; ...
    0.100; 0.070; 0.068; 3.71; 3.178e-4; 4.246e-4; 4.412e-4; 0; 0; 0; -3.71; 0.01];
assert(isequal(p0,expected) && isequal(p0,sloshParams(false,3.71)));
assert(isequal(p0,sloshParams(false,3.71,s)));
assert(isequal(s.State,ref.State) && isequal(rng,original), ...
    'Nominal evaluation must leave both random streams unchanged.');
lo = [1.666; 1.990; 0.008; 0.012; 0.0145; 0.023];
hi = [1.696; 2.030; 0.020; 0.028; 0.0225; 0.030];
assert(all(abs((hi+lo)/2-p0(1:6))<1e-14));
for k = 1:1000
    p = sloshParams(true,3.71,s);
    u = rand(ref,8,1);
    assert(isequal(size(p),[20 1]) && all(isfinite(p)));
    assert(isequal(p(7:20),p0(7:20)));
    assert(all(p(1:6)>=lo & p(1:6)<=hi));
    assert(all(abs(p(1:6)-(lo+(hi-lo).*u(1:6)))<1e-14));
end
assert(isequal(s.State,ref.State) && isequal(rng,original), ...
    'Stream advance or global random state mismatch.');
saved = s.State;
p = sloshParams(true,3.71,s);
s.State = saved;
assert(isequal(p,sloshParams(true,3.71,s)), 'Resume check failed.');
p = sloshParams(true,3.71);
assert(all(p(1:6)>=lo & p(1:6)<=hi) && isequal(p(7:20),p0(7:20)));
p = sloshParams(false,9.81);
assert(p(12)==9.81 && p(19)==-9.81 && p(20)==0.01);
fprintf('M29 v2 OK. Nominal, 1000 draws, stream isolation and resume passed.\n');
end
