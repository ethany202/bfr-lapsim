% RunAllTests.m — Top-level test runner for BFR Lapsim r1.3
%
% Usage:
%   Run all tests (including slow integration tests):
%     results = RunAllTests();
%
%   Run only fast unit tests:
%     results = RunAllTests('unit');
%
%   Run only bug-documenting tests:
%     results = RunAllTests('bug');
%
% Returns a table of results. Rows where Passed=false highlight failures.
%
% Test tags used in this suite:
%   'unit'        — fast, isolated function tests
%   'integration' — slow tests that run makeGGVc or lap (10-60s each)
%   'sanity'      — baseline assertions (should always pass)
%   'bug'         — document known bugs; PASS = bug still present
%   'stub'        — placeholder tests, always skipped (assumeFail)
%   'tire', 'load_transfer', 'cornering', 'long_force', 'ggv', 'lap'

function results = RunAllTests(tag)
    projectRoot = fileparts(fileparts(mfilename('fullpath')));
    addpath(genpath(projectRoot));

    testFolder = fullfile(projectRoot, 'tests');

    if nargin < 1 || isempty(tag)
        results = runtests(testFolder, 'IncludeSubfolders', true);
    else
        results = runtests(testFolder, 'IncludeSubfolders', true, 'Tag', tag);
    end

    disp(table(results));
    fprintf('\n%d passed, %d failed, %d incomplete\n', ...
        sum([results.Passed]), sum([results.Failed]), sum([results.Incomplete]));
end
