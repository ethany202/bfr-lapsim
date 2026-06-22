classdef TireTest < matlab.unittest.TestCase
% Tests for vehicle/tire.m (simple linear model).
%
% Tests assert expected physics behavior. Tests that currently FAIL document
% known model deficiencies — they will PASS once the model is fixed.
%
% Run with: runtests('tests/unit/TireTest.m')

    properties
        OrigPath
        ProjectRoot
    end

    methods (TestClassSetup)
        function setupPath(tc)
            tc.ProjectRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            tc.OrigPath = path();
            % vehicle/ goes first so tire() resolves to vehicle/tire.m
            addpath(fullfile(tc.ProjectRoot, 'vehicle'), '-begin');
        end
    end

    methods (TestClassTeardown)
        function restorePath(tc)
            path(tc.OrigPath);
        end
    end

    % -----------------------------------------------------------------------
    % Sanity / baseline
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'tire', 'sanity'})

        function testFyZeroAtZeroSlip(tc)
            [Fy, ~] = tire(800, 0, 0);
            tc.verifyEqual(Fy, 0, 'AbsTol', 1e-10);
        end

        function testFyPositiveForPositiveAlpha(tc)
            [Fy, ~] = tire(800, 0, deg2rad(5));
            tc.verifyGreaterThan(Fy, 0);
        end

        function testFxFiniteAndNonnegative(tc)
            for Fz = [400, 800, 1200]
                [~, Fx] = tire(Fz, 0, deg2rad(6));
                tc.verifyTrue(isfinite(Fx) && Fx >= 0, ...
                    sprintf('Fx must be finite and >= 0 at Fz=%d', Fz));
            end
        end

    end

    % -----------------------------------------------------------------------
    % Linear region (expected to pass before and after fix)
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'tire'})

        function testFyLinearSmallAngle(tc)
            [Fy6,  ~] = tire(800, 0, deg2rad(6));
            [Fy12, ~] = tire(800, 0, deg2rad(12));
            tc.verifyEqual(Fy6, Fy12 / 2, 'AbsTol', Fy12 * 0.01, ...
                'Fy must be linear with alpha in small-angle region');
        end

        function testFxCappedAt2000N(tc)
            for Fz = [800, 1200, 2000]
                [~, Fx] = tire(Fz, 0, 0);
                tc.verifyLessThanOrEqual(Fx, 2000, ...
                    sprintf('Fx hard cap must be <= 2000 N at Fz=%d N', Fz));
            end
        end

        function testFxReducedAtFullLateral(tc)
            % Friction ellipse: at alpha=12 deg (full lateral), Fx should be less than at alpha=0
            [~, Fx_no_lat]   = tire(800, 0, 0);
            [~, Fx_full_lat] = tire(800, 0, deg2rad(12));
            tc.verifyLessThan(Fx_full_lat, Fx_no_lat, ...
                'Friction ellipse: Fx must decrease at full lateral slip');
        end

        function testPositiveCamberReducesGrip(tc)
            [Fy_zero, ~] = tire(800, 0,          deg2rad(8));
            [Fy_pos,  ~] = tire(800, deg2rad(3),  deg2rad(8));
            tc.verifyLessThan(Fy_pos, Fy_zero, ...
                'Positive camber (IA > 0) must reduce lateral grip');
        end

    end

    % -----------------------------------------------------------------------
    % Physics correctness — these FAIL on the current model; pass after fixes
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'tire', 'physics'})

        function testFySaturatesAtPeakSlip(tc)
            % A real tire peaks near 10-12 deg and falls off. The model must saturate.
            % Currently FAILS: linear model grows without bound past 12 deg.
            [Fy12, ~] = tire(800, 0, deg2rad(12));
            [Fy20, ~] = tire(800, 0, deg2rad(20));
            tc.verifyLessThanOrEqual(Fy20, Fy12, ...
                'Fy must not grow beyond its peak slip angle (saturation required)');
        end

        function testFyHasLoadSensitivity(tc)
            % Real tire mu drops at higher load (load sensitivity).
            % Currently FAILS: mu is constant — no load sensitivity in model.
            [Fy_800,  ~] = tire(800,  0, deg2rad(8));
            [Fy_1600, ~] = tire(1600, 0, deg2rad(8));
            mu_800  = Fy_800  / 800;
            mu_1600 = Fy_1600 / 1600;
            tc.verifyLessThan(mu_1600, mu_800, ...
                'Tire mu must decrease with load (load sensitivity)');
        end

        function testFxNearZeroAtFullLateral(tc)
            % Friction ellipse: when fully saturated laterally, Fx capacity → 0.
            % Bug #2: dimensional error (12^2 vs 12) makes Fx barely decrease.
            % Currently FAILS: Fx reduction at alpha=12 deg is only ~3% instead of 100%.
            [~, Fx_no_lat]   = tire(800, 0, 0);
            [~, Fx_full_lat] = tire(800, 0, deg2rad(12));
            tc.verifyLessThan(Fx_full_lat / Fx_no_lat, 0.05, ...
                'At full lateral slip (alpha=12 deg), Fx must be <5% of zero-slip value');
        end

        function testNegativeCamberEffectBounded(tc)
            % Negative camber adds lateral grip, but the effect is bounded.
            % At -3 deg, a physically reasonable model gives at most ~10% boost.
            % Currently FAILS: exponential IA_loss gives ~37% boost (unbounded).
            [Fy_zero, ~] = tire(800, 0,           deg2rad(8));
            [Fy_neg,  ~] = tire(800, -deg2rad(3), deg2rad(8));
            tc.verifyLessThan(Fy_neg / Fy_zero, 1.10, ...
                'Negative camber grip boost must not exceed 10% at -3 deg (currently ~37%)');
        end

    end

end
