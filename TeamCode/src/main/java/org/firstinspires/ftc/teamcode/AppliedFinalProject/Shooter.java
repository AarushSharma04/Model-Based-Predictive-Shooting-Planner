package org.firstinspires.ftc.teamcode.AppliedFinalProject;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

// - world state x_t: robot pose (from Road Runner) and approximate speed
// - action a = (psi, alpha, r): turret yaw, hood angle, flywheel RPM
//  - dynamics: constant-velocity robot model + projectile model
//  - cost: miss distance at the goal plane + regularization on actuation


@Config
public class Shooter {
    private final DcMotorEx shooterMotor;
    private final Servo hoodServo;
    private final Servo turretServo;

    public static double PREDICTION_HORIZON_S = 0.75;

    public static double GRAVITY_IN_PER_S2 = 386.09;

    public static double GOAL_X_IN = 70.5;   // field X of goal center
    public static double GOAL_Y_IN = 70.5;   // field Y of goal center
    public static double GOAL_Z_IN = 24.0;   // height of goal center above floor

    // shooter geometry (exit point from robot)
    public static double EXIT_X_ROBOT_IN = 9.0;
    public static double EXIT_Y_ROBOT_IN = 0.0;
    public static double EXIT_Z_ROBOT_IN = 10.0;

    public static double MIN_HOOD_DEG = 25.0;
    public static double MAX_HOOD_DEG = 55.0;
    public static double HOOD_STEP_DEG = 0.5;

    public static double MIN_RPM = 1500.0;
    public static double MAX_RPM = 3000.0;
    public static double RPM_STEP = 50.0;

    // RPM -> exit speed map
    public static double K_RPM_TO_V0 = 0.10;   // tune via calibration
    public static double V0_OFFSET  = 0.0;

    // Cost functional weights
    public static double W_Z     = 1.0;
    public static double W_R     = 1e-4;
    public static double W_ALPHA = 1e-4;

    // Hood angle to servo position
    public static double HOOD_MIN_DEG = 25.0;
    public static double HOOD_MAX_DEG = 55.0;
    public static double HOOD_MIN_POS = 0.20;
    public static double HOOD_MAX_POS = 0.80;

    public static double TURRET_MIN_RAD = -Math.PI / 2.0;
    public static double TURRET_MAX_RAD =  Math.PI / 2.0;
    public static double TURRET_MIN_POS = 0.0;
    public static double TURRET_MAX_POS = 1.0;

    public static double MAX_MOTOR_RPM = 6000.0;

    private double currentRpm       = 0.0;
    private double currentHoodDeg   = 40.0;
    private double currentTurretRad = 0.0;

    public Shooter(HardwareMap hardwareMap) {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        hoodServo    = hardwareMap.get(Servo.class,    "shooterServo");
        turretServo  = hardwareMap.get(Servo.class,    "turretMotor");
    }

    public void init() {
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
    }

    
    //One-step planner: given current pose and scalar robot speed, choose the shooter configuration a* = (psi, alpha, r) that minimizes J(a).
    
    public void update(Pose2d pose, double speedInS) {
        // Predict robot pose at t + T under constant-velocity motion.
        Pose2d predictedPose = predictFuturePose(pose, speedInS);

        // Compute shooter exit point in field frame.
        Vec3 shooterOrigin = computeShooterExit(predictedPose);

        // Enumerate discrete actions and pick the cost-minimizing one.
        ShooterAction best = selectBestAction(predictedPose, shooterOrigin);

        // Command hardware to track the chosen action.
        if (best != null) {
            applyAction(best);
        } else {
            // No feasible solution – safe fallback
            shooterMotor.setPower(0.0);
        }
    }

    private Pose2d predictFuturePose(Pose2d pose, double speedInS) {
        double theta = pose.heading.toDouble();

        double dx = speedInS * PREDICTION_HORIZON_S * Math.cos(theta);
        double dy = speedInS * PREDICTION_HORIZON_S * Math.sin(theta);

        return new Pose2d(
                pose.position.x + dx,
                pose.position.y + dy,
                theta
        );
    }

    // Shooter exit point in field frame SE(2).
    private Vec3 computeShooterExit(Pose2d robotPose) {
        double xR = robotPose.position.x;
        double yR = robotPose.position.y;
        double theta = robotPose.heading.toDouble();

        double c = Math.cos(theta);
        double s = Math.sin(theta);

        double xS = xR + c * EXIT_X_ROBOT_IN - s * EXIT_Y_ROBOT_IN;
        double yS = yR + s * EXIT_X_ROBOT_IN + c * EXIT_Y_ROBOT_IN;
        double zS = EXIT_Z_ROBOT_IN;

        return new Vec3(xS, yS, zS);
    }

    private ShooterAction selectBestAction(Pose2d predictedPose, Vec3 shooterOrigin) {
        double dx = GOAL_X_IN - shooterOrigin.x;
        double dy = GOAL_Y_IN - shooterOrigin.y;
        double d  = Math.hypot(dx, dy);
        if (d < 1e-3) {
            return null;
        }

        double deltaZ = GOAL_Z_IN - shooterOrigin.z;

        // Turret yaw is world direction to goal minus robot heading.
        double phiWorld      = Math.atan2(dy, dx);
        double thetaRobot    = predictedPose.heading.toDouble();
        double psiTurretRad  = wrapToPi(phiWorld - thetaRobot);

        double bestCost = Double.POSITIVE_INFINITY;
        ShooterAction best = null;

        for (double hoodDeg = MIN_HOOD_DEG; hoodDeg <= MAX_HOOD_DEG + 1e-6; hoodDeg += HOOD_STEP_DEG) {
            double alphaRad = Math.toRadians(hoodDeg);

            // feasibility check for basically needing d * tan(α) > delta z
            if (d * Math.tan(alphaRad) <= deltaZ) {
                continue;
            }

            for (double rpm = MIN_RPM; rpm <= MAX_RPM + 1e-6; rpm += RPM_STEP) {
                double v0 = rpmToExitSpeed(rpm);
                if (v0 <= 0.0) continue;

                double dzPred = predictDeltaZ(d, alphaRad, v0);
                double ez     = dzPred - deltaZ;

                double cost = W_Z * ez * ez
                        + W_R * sq(rpm     - currentRpm)
                        + W_ALPHA * sq(hoodDeg - currentHoodDeg);

                if (cost < bestCost) {
                    bestCost = cost;
                    best = new ShooterAction(psiTurretRad, hoodDeg, rpm, ez, cost);
                }
            }
        }

        return best;
    }

    // ballistics 
    private double predictDeltaZ(double d, double alphaRad, double v0) {
        double cosA = Math.cos(alphaRad);
        if (Math.abs(cosA) < 1e-6) return 0.0;

        return d * Math.tan(alphaRad)
                - (GRAVITY_IN_PER_S2 * d * d) / (2.0 * v0 * v0 * cosA * cosA);
    }

    // RPM to exit speed map
    private double rpmToExitSpeed(double rpm) {
        return K_RPM_TO_V0 * rpm + V0_OFFSET;
    }

    // applying actions referenced from previous seasons

    private void applyAction(ShooterAction a) {
        // note, servos have internal pid controllers that are tuned by the manufacturer and are more than good for this use case
        
        double turretPos = turretYawToServoPos(a.turretYawRad);
        turretServo.setPosition(turretPos);
        currentTurretRad = a.turretYawRad;

        double hoodPos = hoodAngleToServoPos(a.hoodDeg);
        hoodServo.setPosition(hoodPos);
        currentHoodDeg = a.hoodDeg;

        double power = rpmToMotorPower(a.rpm);
        shooterMotor.setPower(power);
        currentRpm = a.rpm;
    }

    private double turretYawToServoPos(double yawRad) {
        double clamped = clamp(yawRad, TURRET_MIN_RAD, TURRET_MAX_RAD);
        double t = (clamped - TURRET_MIN_RAD) / (TURRET_MAX_RAD - TURRET_MIN_RAD);
        return TURRET_MIN_POS + t * (TURRET_MAX_POS - TURRET_MIN_POS);
    }

    private double hoodAngleToServoPos(double hoodDeg) {
        double clamped = clamp(hoodDeg, HOOD_MIN_DEG, HOOD_MAX_DEG);
        double t = (clamped - HOOD_MIN_DEG) / (HOOD_MAX_DEG - HOOD_MIN_DEG);
        return HOOD_MIN_POS + t * (HOOD_MAX_POS - HOOD_MIN_POS);
    }

    private double rpmToMotorPower(double rpm) {
        double clamped = clamp(rpm, 0.0, MAX_MOTOR_RPM);
        return clamped / MAX_MOTOR_RPM;
    }

    // utilities taken from previous seasons

    private static double sq(double x) {
        return x * x;
    }

    private static double clamp(double v, double lo, double hi) {
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    }

    private static double wrapToPi(double a) {
        while (a <= -Math.PI) a += 2.0 * Math.PI;
        while (a >  Math.PI)  a -= 2.0 * Math.PI;
        return a;
    }

    private static final class Vec3 {
        final double x, y, z;
        Vec3(double x, double y, double z) {
            this.x = x; this.y = y; this.z = z;
        }
    }

    private static final class ShooterAction {
        final double turretYawRad;
        final double hoodDeg;
        final double rpm;
        final double verticalError;
        final double cost;

        ShooterAction(double turretYawRad, double hoodDeg, double rpm,
                      double verticalError, double cost) {
            this.turretYawRad = turretYawRad;
            this.hoodDeg      = hoodDeg;
            this.rpm          = rpm;
            this.verticalError = verticalError;
            this.cost         = cost;
        }
    }
}
