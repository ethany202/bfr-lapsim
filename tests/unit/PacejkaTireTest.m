classdef PacejkaTireTest < matlab.unittest.TestCase
% Tests for personal/tire.m (Pacejka-based model).
%
% Verifies the correct physics that vehicle/tire.m currently lacks.
% All tests here should PASS with the Pacejka model and are intended
% to serve as acceptance criteria for the model replacement.
%
% Run with: runtests('tests/unit/PacejkaTireTest.m')

    properties
        OrigPath
        ProjectRoot
    end

    methods (TestClassSetup)
        function setupPath(tc)
            tc.ProjectRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            tc.OrigPath = path();
            % personal/ goes first so tire() resolves to personal/tire.m (Pacejka)
            addpath(fullfile(tc.ProjectRoot, 'personal'), '-begin');
        end
    end

    methods (TestClassTeardown)
        function restorePath(tc)
            path(tc.OrigPath);
        end
    end

    % -----------------------------------------------------------------------
    % Sanity
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'tire', 'pacejka', 'sanity'})

        function testFyZeroAtZeroSlipZeroCamber(tc)
            [Fy, ~] = tire(800, 0, 0);
            tc.verifyEqual(Fy, 0, 'AbsTol', 1e-9, ...
                'Fy must be exactly zero at alpha=0, IA=0');
        end

        function testFyPositiveForPositiveAlpha(tc)
            [Fy, ~] = tire(800, 0, deg2rad(5));
            tc.verifyGreaterThan(Fy, 0);
        end

        function testFxNonnegative(tc)
            for Fz = [400, 800, 1200]
                [~, Fx] = tire(Fz, 0, deg2rad(6));
                tc.verifyGreaterThanOrEqual(Fx, 0, ...
                    sprintf('Fx must be >= 0 at Fz=%d', Fz));
            end
        end

    end

    % -----------------------------------------------------------------------
    % Core Pacejka physics
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'tire', 'pacejka'})

        function testFySaturatesAndFallsOff(tc)
            % Fy should peak somewhere between 5-20 deg then fall off.
            alphas = deg2rad(1:30);
            Fys = arrayfun(@(a) tire(800, 0, a), alphas);
            [Fy_peak, peakIdx] = max(Fys);
            peak_deg = rad2deg(alphas(peakIdx));

            tc.verifyGreaterThan(peak_deg, 5, 'Pacejka peak must be above 5 deg');
            tc.verifyLessThan(peak_deg, 20, 'Pacejka peak must be below 20 deg');

            Fy_at_20deg = tire(800, 0, deg2rad(20));
            tc.verifyLessThan(Fy_at_20deg, Fy_peak, ...
                'Fy must fall off after peak (Pacejka shape)');
        end

        function testLoadSensitivity(tc)
            % mu_y should decrease at higher Fz.
            [Fy_low,  ~] = tire(800,  0, deg2rad(10));
            [Fy_high, ~] = tire(1600, 0, deg2rad(10));
            mu_low  = Fy_low  / 800;
            mu_high = Fy_high / 1600;
            tc.verifyLessThan(mu_high, mu_low, ...
                'mu_y must decrease at higher Fz (load sensitivity)');
        end

        function testCamberThrustAddsAtSmallSlip(tc)
            % Positive camber thrust should add to Fy when alpha is small and positive.
            [Fy_no_IA, ~] = tire(800, 0,          deg2rad(3));
            [Fy_IA,    ~] = tire(800, deg2rad(2),  deg2rad(3));
            tc.verifyGreaterThan(Fy_IA, Fy_no_IA, ...
                'Positive camber thrust must add lateral force at small slip angles');
        end

        function testFrictionEllipseExcludesCamber(tc)
            % Camber thrust does NOT consume longitudinal capacity.
            % At alpha=0, Fx should be mu_x*Fz regardless of camber.
            [~, Fx_no_IA] = tire(800, 0,          0);
            [~, Fx_IA]    = tire(800, deg2rad(3),  0);
            tc.verifyEqual(Fx_no_IA, Fx_IA, 'AbsTol', 1e-9, ...
                'Camber thrust must not reduce Fx capacity (excluded from friction ellipse)');
        end

        function testFxReducedAtHighLateralDemand(tc)
            % Well past the Pacejka peak, significant lateral fraction is used.
            [~, Fx_lo_lat] = tire(800, 0, 0);
            [~, Fx_hi_lat] = tire(800, 0, deg2rad(20));
            tc.verifyLessThan(Fx_hi_lat, Fx_lo_lat * 0.5, ...
                'Fx capacity must drop substantially at high lateral slip demand');
        end

        function testFxSubstantiallyReducedAtVeryLargeSlip(tc)
            % At alpha=45 deg, Fy_slip/D ≈ 0.94 (Pacejka C=1.30 asymptote).
            % Friction ellipse: Fx = Fx_max * sqrt(1 - (Fy_slip/D)^2) ≈ 0.35 * Fx_max.
            % Test: Fx at 45 deg must be < 45% of Fx at alpha=0.
            [~, Fx_large_alpha] = tire(800, 0, deg2rad(45));
            [~, Fx_zero_alpha]  = tire(800, 0, 0);
            tc.verifyLessThan(Fx_large_alpha, Fx_zero_alpha * 0.45, ...
                'Fx must be substantially reduced at very large slip angles (friction ellipse)');
        end

    end

end
