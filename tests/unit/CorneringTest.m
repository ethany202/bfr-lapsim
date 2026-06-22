classdef CorneringTest < matlab.unittest.TestCase
% Tests for vehicle/corneringForce.m and vehicle/corneringForceV.m.
%
% corneringForce(Ayg, R, car, af, ar)  → [Ay, Mz]   uses V = sqrt(Ayg*R)
% corneringForceV(Ayg, V, car, af, ar) → [Ay, Mz]   takes V directly, no adj factor
%
% Mz sign convention (from code comment): OS > 0, US < 0
%   More front slip → more front Fy → Mz > 0 (front-dominant yaw moment)
%
% Run with: runtests('tests/unit/CorneringTest.m')

    properties
        Car
        CarHighRoll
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
        function buildCars(tc)
            tc.Car         = make_test_car();
            tc.CarHighRoll = make_test_car();
            tc.CarHighRoll.sus.rgf = 80000;
        end
    end

    % -----------------------------------------------------------------------
    % Sanity / kinematics
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'cornering', 'sanity'})

        function testZeroSlipNearZeroForce(tc)
            [Ay, Mz] = corneringForce(0.1, 10, tc.Car, 0, 0);
            tc.verifyLessThan(abs(Ay), 0.5, 'Ay must be near-zero at zero slip angles');
            tc.verifyLessThan(abs(Mz), 5,   'Mz must be near-zero at zero slip angles');
        end

        function testAyPositiveForPositiveSlip(tc)
            [Ay, ~] = corneringForce(10, 10, tc.Car, deg2rad(8), deg2rad(6));
            tc.verifyGreaterThan(Ay, 0, 'Ay must be positive for positive slip angles');
        end

        function testLoadTransferCouplingDirection(tc)
            % At higher Ay, outside wheel carries more load.
            % Per loadTransfer convention: Ay > 0 → col 1 (left) is outside.
            Fz_lo = loadTransfer(tc.Car, 5,  0, sqrt(5  * 10));
            Fz_hi = loadTransfer(tc.Car, 15, 0, sqrt(15 * 10));
            tc.verifyGreaterThan(Fz_hi(1,1), Fz_lo(1,1), ...
                'Outer front wheel (col 1) must carry more load at higher Ay');
        end

    end

    % -----------------------------------------------------------------------
    % corneringForce properties
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'cornering'})

        function testRollStiffnessDoesNotReduceAy(tc)
            % A stiffer anti-roll bar redistributes load between inner/outer wheels but
            % does not reduce total lateral force for a linear tire (constant mu).
            % For a nonlinear tire, more even loading actually increases total Fy.
            % Currently FAILS: adj = 1 - (rgf/40000/50) artificially scales Ay down.
            af = deg2rad(8); ar = deg2rad(6);
            [Ay_std,  ~] = corneringForce(10, 10, tc.Car,         af, ar);
            [Ay_high, ~] = corneringForce(10, 10, tc.CarHighRoll, af, ar);
            tc.verifyGreaterThanOrEqual(Ay_high, Ay_std * 0.99, ...
                'Higher roll stiffness must not reduce lateral acceleration');
        end

        function testMzSignWithMoreFrontSlip(tc)
            % More front slip → more front Fy → higher Mz (per code convention).
            [~, Mz_front] = corneringForce(10, 10, tc.Car, deg2rad(10), deg2rad(4));
            [~, Mz_rear]  = corneringForce(10, 10, tc.Car, deg2rad(4),  deg2rad(10));
            tc.verifyGreaterThan(Mz_front, Mz_rear, ...
                'More front slip must produce higher Mz than more rear slip');
        end

        function testMzZeroAtBalancedSlip(tc)
            % Approximately balanced slip (af ≈ ar * b/a) should give Mz ≈ 0.
            % wdf=0.48 → b=0.756m, a=0.819m → balance at af ≈ ar*(b/a) ≈ 0.92*ar.
            wb  = tc.Car.sus.wb;
            wdf = tc.Car.sus.wdf;
            b = wb * wdf;
            a = wb - b;
            ar = deg2rad(7);
            af = ar * b / a;
            [~, Mz] = corneringForce(10, 10, tc.Car, af, ar);
            % Not exact due to load transfer asymmetry, but should be small
            tc.verifyLessThan(abs(Mz), 500, ...
                'Mz should be small when slip angles are near balance ratio');
        end

    end

    % -----------------------------------------------------------------------
    % corneringForceV vs corneringForce consistency
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'cornering'})

        function testCorneringVsCorneringForceVMzMatch(tc)
            % Both functions use the same geometry; Mz should agree.
            % (Ay differs by the adj factor in corneringForce.)
            Ayg = 10; R = 10;
            V = sqrt(Ayg * R);
            af = deg2rad(7); ar = deg2rad(6);
            [~, Mz_R] = corneringForce(Ayg, R,  tc.Car, af, ar);
            [~, Mz_V] = corneringForceV(Ayg, V, tc.Car, af, ar);
            tc.verifyEqual(Mz_R, Mz_V, 'AbsTol', 0.1, ...
                'Mz must match between corneringForce and corneringForceV at same V');
        end

        function testCorneringForceVNoAdjFactor(tc)
            % corneringForceV returns sum(Fy)/m directly (no adj scaling).
            af = deg2rad(7); ar = deg2rad(5);
            Ayg = 8; V = 12;
            [Ay_V, ~] = corneringForceV(Ayg, V, tc.Car, af, ar);
            % Reproduce expected Ay manually: sum tire forces at these conditions
            Fz = loadTransfer(tc.Car, Ayg, 0, V);
            alpha_mat = [af, af; ar, ar];
            Fy_sum = 0;
            for t = 1:4
                [f, ~] = tire(Fz(t), 0, alpha_mat(t));
                Fy_sum = Fy_sum + f;
            end
            expected_Ay = Fy_sum / tc.Car.m;
            tc.verifyEqual(Ay_V, expected_Ay, 'AbsTol', 1e-9, ...
                'corneringForceV must return sum(Fy)/m without adj correction');
        end

    end

    % -----------------------------------------------------------------------
    % Physics correctness
    % -----------------------------------------------------------------------
    methods (Test, TestTags = {'unit', 'cornering', 'physics'})

        function testAckermannGeometryInSlipAngles(tc)
            % The outer wheel has a larger slip angle than the inner wheel: alpha_outer = af ± tw/(2*R).
            src = fileread(fullfile(tc.ProjectRoot, 'vehicle', 'corneringForce.m'));
            tc.verifyTrue(contains(src, 'tw/(2') || contains(src, 'tw / 2'), ...
                'corneringForce must apply Ackermann correction: alpha_outer = af ± tw/(2*R)');
        end

        function testCamberGradientAffectsAy(tc)
            % A non-zero inclination angle gradient (iag) means camber changes with
            % lateral load transfer, which should affect tire lateral force.
            car_no_iag   = make_test_car();
            car_with_iag = make_test_car();
            car_with_iag.sus.iag = deg2rad(5);
            af = deg2rad(8); ar = deg2rad(6);
            [Ay_no_iag,   ~] = corneringForce(10, 10, car_no_iag,   af, ar);
            [Ay_with_iag, ~] = corneringForce(10, 10, car_with_iag, af, ar);
            tc.verifyGreaterThan(abs(Ay_with_iag - Ay_no_iag), 0.1, ...
                'Camber gradient (iag=5 deg) must change lateral acceleration by >0.1 m/s²');
        end

    end

end
