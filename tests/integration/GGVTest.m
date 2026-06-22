classdef GGVTest < matlab.unittest.TestCase
% Integration tests for vehicle/makeGGVc.m
%
% makeGGVc(car) → ggv struct with 5 spline fields:
%   ggv.cornering    — curvature → max speed [m/s]
%   ggv.corneringAy  — speed → Ay limit [m/s^2]
%   ggv.accel        — speed → max Ax [m/s^2]
%   ggv.deccel       — speed → max |Ax| braking [m/s^2]
%   ggv.power        — speed → engine power [W]
%
% NOTE: These tests call makeGGVc which takes ~10-30 seconds.
%       Run selectively with: runtests('tests/integration/GGVTest.m')
%
% Run with: runtests('tests/integration/GGVTest.m', 'Tag', 'integration')

    properties
        Car
        GGV
        OrigPath
        ProjectRoot
    end

    methods (TestClassSetup)
        function setupPath(tc)
            tc.ProjectRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            tc.OrigPath = path();
            addpath(genpath(tc.ProjectRoot));
            addpath(fullfile(tc.ProjectRoot, 'vehicle'), '-begin');
        end

        function buildGGV(tc)
            tc.Car = make_test_car();
            tc.GGV = makeGGVc(tc.Car);
        end
    end

    methods (TestClassTeardown)
        function restorePath(tc)
            path(tc.OrigPath);
        end
    end

    % -----------------------------------------------------------------------
    % Struct integrity
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'integration', 'ggv', 'sanity'})

        function testGGVStructHasAllFields(tc)
            required = {'accel', 'deccel', 'cornering', 'corneringAy', 'power'};
            for i = 1:numel(required)
                tc.verifyTrue(isfield(tc.GGV, required{i}), ...
                    sprintf('ggv must have field: %s', required{i}));
            end
        end

        function testSplinesSupportEvaluation(tc)
            V_test   = 15;
            c_test   = 1/10;
            Ax_accel = ppval(tc.GGV.accel,       V_test);
            Ax_deccel = ppval(tc.GGV.deccel,      V_test);
            V_corn   = ppval(tc.GGV.cornering,    c_test);
            Ay_corn  = ppval(tc.GGV.corneringAy,  V_test);
            P        = ppval(tc.GGV.power,         V_test);
            tc.verifyTrue(isfinite(Ax_accel),  'accel spline must return finite value');
            tc.verifyTrue(isfinite(Ax_deccel), 'deccel spline must return finite value');
            tc.verifyTrue(isfinite(V_corn),    'cornering spline must return finite value');
            tc.verifyTrue(isfinite(Ay_corn),   'corneringAy spline must return finite value');
            tc.verifyTrue(isfinite(P),         'power spline must return finite value');
        end

    end

    % -----------------------------------------------------------------------
    % Physical bounds
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'integration', 'ggv'})

        function testCorneringSpeedsPositive(tc)
            curvatures = 1./(3:3:30);
            for c = curvatures
                V = ppval(tc.GGV.cornering, c);
                tc.verifyGreaterThan(V, 0, ...
                    sprintf('Cornering speed must be positive at c=%.3f', c));
            end
        end

        function testCorneringSpeedMonotonicallyDecreases(tc)
            % Tighter radius (higher curvature) → lower speed.
            curvatures = 1./[30, 15, 9, 6, 3];
            speeds = arrayfun(@(c) ppval(tc.GGV.cornering, c), curvatures);
            tc.verifyTrue(issorted(speeds, 'descend'), ...
                'Cornering speed must decrease as radius decreases (curvature increases)');
        end

        function testCorneringAyInPhysicalRange(tc)
            V_range = 5:5:30;
            for V = V_range
                Ay = ppval(tc.GGV.corneringAy, V);
                tc.verifyGreaterThan(Ay,  5, sprintf('Ay must exceed 5 m/s^2 at V=%d', V));
                tc.verifyLessThan(Ay,    40, sprintf('Ay must be below 40 m/s^2 at V=%d', V));
            end
        end

        function testAccelDecreaseWithSpeed(tc)
            Ax_lo = ppval(tc.GGV.accel, 5);
            Ax_hi = ppval(tc.GGV.accel, 30);
            tc.verifyGreaterThan(Ax_lo, Ax_hi, ...
                'Max Ax must decrease as speed increases (power limit)');
        end

        function testDeccelPositiveAtAllSpeeds(tc)
            % ggv.deccel stores raw braking Ax (negative). lap.m negates it.
            V_range = 5:5:30;
            for V = V_range
                Ax = ppval(tc.GGV.deccel, V);
                tc.verifyLessThan(Ax, 0, ...
                    sprintf('Deccel spline must return negative braking Ax at V=%d', V));
            end
        end

    end

    % -----------------------------------------------------------------------
    % Convergence quality
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'integration', 'ggv'})

        function testCorneringSpeedsAreConsistentWithAy(tc)
            % V_corner = sqrt(Ay * R). Verify cornering and corneringAy agree.
            curvatures = 1./[6, 10, 15, 20];
            for c = curvatures
                R  = 1/c;
                V  = ppval(tc.GGV.cornering, c);
                Ay = ppval(tc.GGV.corneringAy, V);
                Ay_from_V = V^2 * c;
                tc.verifyEqual(Ay_from_V, Ay, 'RelTol', 0.05, ...
                    sprintf('V^2/R must match corneringAy at c=%.3f', c));
            end
        end

    end

    % -----------------------------------------------------------------------
    % Placeholder stubs for future extension
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'integration', 'ggv', 'stub'})

        function testGGVMatchesTelemetryStub(tc)
            % TODO: Compare ggv.cornering speeds to logged data from Autocross Run 2.csv
            % Expected: cornering speed at R=10m within 15% of logged data average.
            tc.assumeFail('Stub: telemetry comparison not yet implemented');
        end

    end

end
