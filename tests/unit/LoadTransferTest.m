classdef LoadTransferTest < matlab.unittest.TestCase
% Tests for vehicle/loadTransfer.m
%
% Fz output is a 2x2 matrix: [front_left, front_right; rear_left, rear_right]
%
% Sign convention (from loadTransfer.m formula):
%   Ay > 0 → col 1 (left) GAINS load (outside), col 2 (right) LOSES load (inside).
%   Ax > 0 (accel forward) → rear gains, front loses.
%
% Bug: downforce is applied as DF*CoP to EACH front wheel and DF*(1-CoP) to EACH
% rear wheel, doubling total aerodynamic load. Tests encode the CORRECT behavior
% (adds exactly once); they currently FAIL and will pass after the bug is fixed.
%
% Run with: runtests('tests/unit/LoadTransferTest.m')

    properties
        Car
        CarNoAero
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
    end

    methods (TestClassTeardown)
        function restorePath(tc)
            path(tc.OrigPath);
        end
    end

    methods (TestMethodSetup)
        function buildCar(tc)
            tc.Car = make_test_car();
            tc.CarNoAero = make_test_car();
            tc.CarNoAero.aero.ClA = 0;
        end
    end

    % -----------------------------------------------------------------------
    % Static / symmetry
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'load_transfer', 'sanity'})

        function testSymmetryAtRest(tc)
            Fz = loadTransfer(tc.Car, 0, 0, 0);
            W  = tc.Car.m * 9.81;
            tc.verifyEqual(Fz(:,1), Fz(:,2), 'AbsTol', 1e-6, ...
                'Left and right loads must be equal at Ay=Ax=V=0');
            tc.verifyEqual(sum(Fz(:)), W, 'AbsTol', 0.1, ...
                'Total wheel load must equal m*g at rest (no aero at V=0)');
        end

        function testStaticFrontRearSplit(tc)
            Fz  = loadTransfer(tc.Car, 0, 0, 0);
            W   = tc.Car.m * 9.81;
            wdf = tc.Car.sus.wdf;
            tc.verifyEqual(sum(Fz(1,:)), W * wdf,     'AbsTol', 0.1, ...
                'Front total load must equal W*wdf at rest');
            tc.verifyEqual(sum(Fz(2,:)), W * (1-wdf), 'AbsTol', 0.1, ...
                'Rear total load must equal W*(1-wdf) at rest');
        end

    end

    % -----------------------------------------------------------------------
    % Lateral load transfer
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'load_transfer'})

        function testLateralTransferDirection(tc)
            % Convention: Ay > 0 → col 1 (left) is the outside tire and gains load.
            Fz = loadTransfer(tc.Car, 10, 0, 0);
            tc.verifyGreaterThan(Fz(1,1), Fz(1,2), ...
                'Front-left (outside at Ay > 0) must carry more load than front-right (inside)');
            tc.verifyGreaterThan(Fz(2,1), Fz(2,2), ...
                'Rear-left (outside at Ay > 0) must carry more load than rear-right (inside)');
        end

        function testLateralSumConserved(tc)
            % Total load must equal m*g regardless of Ay (no aero case).
            W = tc.CarNoAero.m * 9.81;
            for Ay = [0, 5, 10, 20]
                Fz = loadTransfer(tc.CarNoAero, Ay, 0, 0);
                tc.verifyEqual(sum(Fz(:)), W, 'AbsTol', 0.5, ...
                    sprintf('Total load must equal m*g at Ay=%.0f (no aero)', Ay));
            end
        end

        function testLateralTransferScalesWithCG(tc)
            % Higher CG → more lateral load transfer per g.
            car_lo = make_test_car(); car_lo.cg = 0.25;
            car_hi = make_test_car(); car_hi.cg = 0.50;
            Fz_lo = loadTransfer(car_lo, 10, 0, 0);
            Fz_hi = loadTransfer(car_hi, 10, 0, 0);
            dW_lo = Fz_lo(1,1) - Fz_lo(1,2);
            dW_hi = Fz_hi(1,1) - Fz_hi(1,2);
            tc.verifyGreaterThan(dW_hi, dW_lo, ...
                'Higher CG must produce more lateral load transfer');
        end

        function testInsideWheelUnloadsAtHighAy(tc)
            % At very high lateral, the inside (col 2) tire should approach zero.
            Fz = loadTransfer(tc.Car, 25, 0, 0);
            tc.verifyLessThan(Fz(1,2), 100, ...
                'Front-right (inside at Ay=25) must be nearly unloaded');
        end

    end

    % -----------------------------------------------------------------------
    % Longitudinal load transfer
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'load_transfer'})

        function testBrakingLoadsForwardBias(tc)
            Fz = loadTransfer(tc.Car, 0, -10, 0);
            tc.verifyGreaterThan(sum(Fz(1,:)), sum(Fz(2,:)), ...
                'Braking (Ax < 0) must transfer load to front axle');
        end

        function testAccelLoadsRearBias(tc)
            Fz = loadTransfer(tc.Car, 0, 5, 0);
            tc.verifyGreaterThan(sum(Fz(2,:)), sum(Fz(1,:)), ...
                'Acceleration (Ax > 0) must transfer load to rear axle');
        end

        function testLongitudinalSumConserved(tc)
            W = tc.CarNoAero.m * 9.81;
            for Ax = [-10, -5, 0, 3, 8]
                Fz = loadTransfer(tc.CarNoAero, 0, Ax, 0);
                tc.verifyEqual(sum(Fz(:)), W, 'AbsTol', 0.5, ...
                    sprintf('Total load must equal m*g at Ax=%.0f (no aero)', Ax));
            end
        end

    end

    % -----------------------------------------------------------------------
    % Aerodynamic downforce
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'load_transfer', 'aero'})

        function testAeroDownforceAdds(tc)
            W  = tc.Car.m * 9.81;
            Fz = loadTransfer(tc.Car, 0, 0, 30);
            tc.verifyGreaterThan(sum(Fz(:)), W, ...
                'Total wheel load must exceed m*g at V=30 m/s (downforce)');
        end

        function testAeroAddsExactlyOnce(tc)
            % Downforce from wings should add exactly one DF to total wheel load.
            % Currently FAILS: DFz matrix double-counts — total aero = 2*DF.
            V  = 30;
            DF = tc.Car.aero.ClA * 1.225 * 0.5 * V^2;
            W  = tc.Car.m * 9.81;
            Fz = loadTransfer(tc.Car, 0, 0, V);
            actual_aero = sum(Fz(:)) - W;
            tc.verifyEqual(actual_aero, DF, 'AbsTol', 1.0, ...
                'Total wheel load at speed must exceed static weight by exactly DF (not 2*DF)');
        end

        function testAeroFrontRearDistribution(tc)
            % Front aero load must equal DF * CoP (centre-of-pressure split).
            % Currently FAILS: bug gives 2*DF*CoP on the front axle.
            V   = 30;
            CoP = tc.Car.aero.CoP;
            DF  = tc.Car.aero.ClA * 1.225 * 0.5 * V^2;
            W   = tc.Car.m * 9.81;
            Fz  = loadTransfer(tc.Car, 0, 0, V);
            front_aero = sum(Fz(1,:)) - W * tc.Car.sus.wdf;
            tc.verifyEqual(front_aero, DF * CoP, 'AbsTol', 1.0, ...
                'Front aero load must equal DF*CoP (CoP fraction of total downforce)');
        end

    end

end
