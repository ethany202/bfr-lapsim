classdef LapTest < matlab.unittest.TestCase
% Integration tests for core/lap.m
%
% lap(car, ggv, track, closed, refLap) → [lapTime, dat]
%   dat.V      — velocity profile [m/s]
%   dat.lapTime — total lap time [s]
%   dat.Ays, dat.Axs — lateral/longitudinal acceleration profiles
%
% NOTE: These tests build a GGV and run a full lap — each test takes ~30-60s.
%       Run selectively: runtests('tests/integration/LapTest.m')
%
% Physics-correctness tests assert what the model SHOULD do.
% Tests that currently FAIL document known deficiencies; they pass after fixes.

    properties
        Car
        GGV
        Track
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

        function buildCarAndGGV(tc)
            tc.Car   = make_test_car();
            tc.GGV   = makeGGVc(tc.Car);
            tc.Track = make_simple_track();
        end
    end

    methods (TestClassTeardown)
        function restorePath(tc)
            path(tc.OrigPath);
        end
    end

    % -----------------------------------------------------------------------
    % Basic sanity
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'integration', 'lap', 'sanity'})

        function testLapTimePositive(tc)
            [lapTime, ~] = lap(tc.Car, tc.GGV, tc.Track, 0);
            tc.verifyGreaterThan(lapTime, 0, 'Lap time must be positive');
        end

        function testLapTimeReasonableRange(tc)
            % Simple track: ~50m straight + ~47m arc. At FSAE speeds, expect 5-30s.
            [lapTime, ~] = lap(tc.Car, tc.GGV, tc.Track, 0);
            tc.verifyGreaterThan(lapTime, 3,  'Lap time too short (physics error)');
            tc.verifyLessThan(lapTime,    60, 'Lap time too long (convergence issue)');
        end

        function testVelocityProfilePositive(tc)
            [~, dat] = lap(tc.Car, tc.GGV, tc.Track, 0);
            tc.verifyTrue(all(dat.V > 0), 'All velocities in profile must be positive');
        end

        function testLapTimeSelfConsistent(tc)
            % lapTime must equal sum(lengths ./ Vs) as computed in lap.m.
            [lapTime, dat] = lap(tc.Car, tc.GGV, tc.Track, 0);
            lengths = tc.Track(:,1);
            expected = sum(lengths ./ dat.V);
            tc.verifyEqual(lapTime, expected, 'RelTol', 1e-9, ...
                'dat.lapTime must equal sum(lengths / Vs)');
        end

    end

    % -----------------------------------------------------------------------
    % Physical constraints on velocity profile
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'integration', 'lap'})

        function testVelocityDoesNotExceedCorneringEnvelope(tc)
            [~, dat] = lap(tc.Car, tc.GGV, tc.Track, 0);
            curvatures = tc.Track(:,2);
            V_profile  = dat.V;
            c_min = 1e-4;  % below this, straight — no cornering limit applies
            for i = 1:length(curvatures)
                c = curvatures(i);
                if c > c_min
                    V_limit = ppval(tc.GGV.cornering, c);
                    tc.verifyLessThanOrEqual(V_profile(i), V_limit * 1.01, ...
                        sprintf('Speed at point %d exceeds cornering envelope', i));
                end
            end
        end

        function testStraightSpeedsDoNotExceedTopSpeed(tc)
            % Straight section speeds (first 50 points) must not exceed car top speed.
            [~, dat] = lap(tc.Car, tc.GGV, tc.Track, 0);
            maxVel = tc.Car.pwr.maxVel;  % top speed at redline in 6th gear [m/s]
            tc.verifyLessThan(max(dat.V(1:50)), maxVel * 1.05, ...
                'Straight speeds must not exceed car top speed (pwr.maxVel)');
        end

    end

    % -----------------------------------------------------------------------
    % Physics correctness — these FAIL on the current model; pass after fixes
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'integration', 'lap', 'physics'})

        function testTrackwidthDoesNotAffectStraightSpeed(tc)
            % Trackwidth affects cornering geometry, not straight-line speed.
            % Bug #6: relspd = -0.4*(tw-1.245) is multiplied into ALL velocities,
            %         including straights where it has no physical basis.
            % Currently FAILS: wider car runs slower on the straight section.
            car_wide = make_test_car();
            car_wide.sus.tw = 1.40;
            ggv_wide = makeGGVc(car_wide);

            [~, dat_std]  = lap(tc.Car,   tc.GGV,   tc.Track, 0);
            [~, dat_wide] = lap(car_wide, ggv_wide, tc.Track, 0);

            mean_std  = mean(dat_std.V(1:50));
            mean_wide = mean(dat_wide.V(1:50));
            ratio     = mean_wide / mean_std;
            tc.verifyEqual(ratio, 1.0, 'AbsTol', 0.02, ...
                'Trackwidth must not change straight-line speed (relspd correction is geometry-only)');
        end

        function testAyRateLimitInBothPasses(tc)
            % A lateral acceleration rate limit is physically meaningful in both
            % the forward (accelerating into a corner) and backward (braking into a corner)
            % passes of the simulation.
            % Bug #7: dAy_max only appears in the backward pass.
            % Currently FAILS: no rate-limit code exists in the forward pass.
            lapSrc = fileread(fullfile(tc.ProjectRoot, 'core', 'lap.m'));
            bwd_start = strfind(lapSrc, 'for i = n:-1:1');
            rate_limit_uses = strfind(lapSrc, 'dAy_max');
            tc.assertFalse(isempty(bwd_start), 'Could not locate backward pass loop');
            tc.assertFalse(isempty(rate_limit_uses), 'dAy_max not found in lap.m');
            has_fwd_use = any(rate_limit_uses < bwd_start(1));
            tc.verifyTrue(has_fwd_use, ...
                'dAy_max rate limit must appear in the forward pass, not only the backward pass');
        end

    end

    % -----------------------------------------------------------------------
    % Placeholder stubs
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'integration', 'lap', 'stub'})

        function testAccelRunTimeStub(tc)
            % TODO: 95m straight time should be within ±0.2s of competition result.
            % Expected: ~3.5-4.5s based on FSAE acceleration event.
            tc.assumeFail('Stub: requires calibrated reference time');
        end

        function testSkidpadTimeStub(tc)
            % TODO: Skidpad time from ggv.cornering(1/skidpad_R) vs manual calc.
            % Skidpad R = 15.25/2 + 0.25 + tw + 0.1 ≈ 9.27m for default tw.
            tc.assumeFail('Stub: requires calibrated reference time');
        end

        function testFuelCalculationLHVBug(tc)
            % TODO: lap.m uses LHV=30000 kJ/kg — matches neither gasoline (44000)
            % nor ethanol (26800). Additional /0.7 and *1.5 multipliers unexplained.
            % Net effect: reported fuel = ~2.14× physical estimate.
            tc.assumeFail('Stub: fuel model audit not yet implemented');
        end

    end

end
