classdef LongForceTest < matlab.unittest.TestCase
% Tests for vehicle/longForce.m
%
% longForce(Axg, car, V, dir) → [Ax, P_eng]
%   dir =  1: acceleration (rear-wheel drive only)
%   dir = -1: braking (all 4 wheels)
%
% Run with: runtests('tests/unit/LongForceTest.m')

    properties
        Car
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
        end
    end

    % -----------------------------------------------------------------------
    % Sign / direction
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'long_force', 'sanity'})

        function testBrakingReturnsNegativeAx(tc)
            [Ax, ~] = longForce(5, tc.Car, 15, -1);
            tc.verifyLessThan(Ax, 0, 'Braking (dir=-1) must return negative Ax');
        end

        function testAccelReturnsPositiveAx(tc)
            [Ax, ~] = longForce(1, tc.Car, 10, 1);
            tc.verifyGreaterThan(Ax, 0, 'Acceleration (dir=1) must return positive Ax');
        end

        function testBrakingPowerIsZero(tc)
            [~, P] = longForce(5, tc.Car, 15, -1);
            tc.verifyEqual(P, 0, 'P_eng must be 0 during braking');
        end

    end

    % -----------------------------------------------------------------------
    % Gear selection
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'long_force', 'gears'})

        function testGear1SelectedAtLowSpeed(tc)
            % At V=5 m/s, gear 1 RPM should be well below redline.
            primaryGear = tc.Car.pwr.primaryGear;
            finalGear   = tc.Car.pwr.finalGear;
            g1_ratio    = primaryGear * finalGear * tc.Car.pwr.gears(1);
            V = 5;
            revs_g1 = 60 * g1_ratio * V / (2*pi*tc.Car.tireRadius);
            tc.verifyLessThan(revs_g1, tc.Car.pwr.redline, ...
                'Gear 1 must be below redline at V=5 m/s (confirms gear 1 is selected)');
        end

        function testGear6SelectedAtHighSpeed(tc)
            % At V=30 m/s, gear 1 must exceed redline and gear 6 must not.
            primaryGear = tc.Car.pwr.primaryGear;
            finalGear   = tc.Car.pwr.finalGear;
            g1_ratio    = primaryGear * finalGear * tc.Car.pwr.gears(1);
            g6_ratio    = primaryGear * finalGear * tc.Car.pwr.gears(end);
            V = 30;
            revs_g1 = 60 * g1_ratio * V / (2*pi*tc.Car.tireRadius);
            revs_g6 = 60 * g6_ratio * V / (2*pi*tc.Car.tireRadius);
            tc.verifyGreaterThan(revs_g1, tc.Car.pwr.redline, ...
                'Gear 1 must exceed redline at V=30 m/s');
            tc.verifyLessThan(revs_g6, tc.Car.pwr.redline, ...
                'Gear 6 must be below redline at V=30 m/s (selected)');
        end

    end

    % -----------------------------------------------------------------------
    % Power and traction limits
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'long_force'})

        function testDragReducesNetForce(tc)
            car_lo = make_test_car(); car_lo.aero.CdA = 0.1;
            car_hi = make_test_car(); car_hi.aero.CdA = 2.5;
            V = 25;
            [Ax_lo, ~] = longForce(5, car_lo, V, 1);
            [Ax_hi, ~] = longForce(5, car_hi, V, 1);
            tc.verifyGreaterThan(Ax_lo, Ax_hi, ...
                'Higher CdA must produce lower Ax due to aero drag');
        end

        function testAxDecreasesWithSpeed(tc)
            % Power-limited regime: Ax must fall as V rises.
            [Ax_lo, ~] = longForce(1, tc.Car, 5,  1);
            [Ax_hi, ~] = longForce(1, tc.Car, 30, 1);
            tc.verifyGreaterThan(Ax_lo, Ax_hi, ...
                'Ax must be lower at V=30 than V=5 (power limit at high speed)');
        end

        function testTractionLimitsAtLowSpeed(tc)
            % At V=3, traction (not engine) is limiting.
            % Doubling powerMultiplier should not significantly change Ax.
            car_std = make_test_car();
            car_2x  = makeCar2(230, 0.35, 1.245, 1.575, 0.48, 0.55, 2.5, 0.6, 0.4, ...
                                "", 40/11, 2.0, 40000, 0);
            V = 3;
            [Ax_std, ~] = longForce(1, car_std, V, 1);
            [Ax_2x,  ~] = longForce(1, car_2x,  V, 1);
            % If traction-limited, both cars are capped at the same friction limit.
            tc.verifyEqual(Ax_2x, Ax_std, 'AbsTol', 0.5, ...
                'At V=3, traction limits Ax — doubling engine power should not change Ax');
        end

        function testRWDOnlyInAcceleration(tc)
            % Acceleration uses only rear wheels (Fx = sum(Fx(2,:))).
            % Verify: a car with zero front load (no front friction) still accelerates.
            car_front_zero = make_test_car();
            car_front_zero.sus.wdf = 0.01;  % nearly all weight on rear
            [Ax, ~] = longForce(1, car_front_zero, 10, 1);
            tc.verifyGreaterThan(Ax, 0, ...
                'Car should still accelerate at V=10 even with negligible front weight (RWD)');
        end

    end

    % -----------------------------------------------------------------------
    % Physics correctness — these FAIL on the current model; pass after fixes
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'long_force', 'physics'})

        function testPowerMultiplierIsExact(tc)
            % powerMultiplier=1.0 must produce exactly the torque in the data file.
            % Bug #8: makeCar2 multiplies by 1.15 unconditionally, so
            %         powerMultiplier=1.0 gives 115% of file torque.
            % Currently FAILS: ppval returns 1.15× the raw file value.
            torque_file = fullfile(tc.ProjectRoot, 'data', 'powertrain', 'torque_curve.xlsx');
            raw = readmatrix(torque_file);
            raw_rpm = raw(:,1);
            raw_Nm  = raw(:,2);
            test_rpm = 9000;
            [~, idx] = min(abs(raw_rpm - test_rpm));
            expected_Nm = raw_Nm(idx);

            car_1x = makeCar2(230, 0.35, 1.245, 1.575, 0.48, 0.55, 2.5, 0.6, 0.4, ...
                               "", 40/11, 1.0, 40000, 0);
            actual_Nm = ppval(car_1x.pwr.torque, raw_rpm(idx));
            tc.verifyEqual(actual_Nm, expected_Nm, 'RelTol', 0.01, ...
                'powerMultiplier=1.0 must give raw file torque — hardcoded *1.15 violates this');
        end

        function testDrivetrainEfficiencyExists(tc)
            % Drivetrain losses (typically 10-15% for chain drive) must be modeled.
            % Bug #9: car.pwr has no drivetrainEff field — engine torque reaches
            %         wheels with no transmission loss.
            % Currently FAILS: field does not exist.
            tc.verifyTrue(isfield(tc.Car.pwr, 'drivetrainEff'), ...
                'car.pwr.drivetrainEff must exist to model transmission losses');
        end

        function testBrakeBiasExists(tc)
            % Brake bias (front/rear split) is required for realistic braking simulation.
            % Bug #10: no brake bias applied — all 4 wheels brake at their friction limit.
            % Currently FAILS: field does not exist.
            tc.verifyTrue(isfield(tc.Car.pwr, 'brakeBias'), ...
                'car.pwr.brakeBias must exist to model front/rear brake distribution');
        end

    end

end
