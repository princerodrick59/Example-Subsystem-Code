package frc.robot.subsystems.LimelightGlobalPose;

import dev.doglog.DogLog;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;

/**
 * Vision subsystem using Figure of Merit (FOM) based localization for Limelight 4 cameras.
 *
 * How it works:
 * 1. Each cycle, polls all cameras for AprilTag pose estimates
 * 2. Selects the best camera based on closest tag distance (MT2 uses single best tag)
 * 3. Calculates a "Figure of Merit" (FOM) for both vision and odometry
 *    - Lower FOM = more trustworthy
 *    - Vision FOM increases with robot speed, rotation, and tag distance
 *    - Odometry FOM increases over time due to drift (wheel slip, collisions)
 * 4. Uses the FOM ratio to scale standard deviations fed to the pose estimator
 *    - When vision is trusted (low FOM), std devs are lower (tighter fusion)
 *    - When odometry is trusted, std devs are higher (looser fusion)
 *
 * MegaTag1 (MT1): Used for rotation updates only (rejects x,y with infinite std dev)
 * MegaTag2 (MT2): Used for position updates only (rejects rotation with infinite std dev)
 */
public class Vision extends SubsystemBase {

    private static final String[] CAMERAS = {"limelight-front", "limelight-back"};

    public static final AprilTagFieldLayout aprilTagLayout =
            AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    // Rejection thresholds
    private static final double MAX_AMBIGUITY = 0.3;  // Reject single-tag poses with high ambiguity
    private static final double MAX_TAG_DISTANCE_MT2 = 5.0;  // Reject MT2 poses from tags beyond 5m
    private static final double MAX_TAG_DISTANCE_MT1 = 7.0;  // MT1 rotation valid at longer range

    // Standard deviation bases (meters for linear, radians for angular)
    private static final double LINEAR_STD_DEV_BASE = 0.02;
    private static final double ANGULAR_STD_DEV_BASE = 0.06;

    // Use large finite value instead of Double.POSITIVE_INFINITY for numerical stability.
    // WPILib's pose estimator handles this as "effectively ignore this axis".
    // If pose jumps occur, try Double.POSITIVE_INFINITY instead.
    private static final double INFINITE_STD_DEV = 999.0;

    // FOM tuning constants
    private static final double SPEED_WEIGHT = 0.15;      // Vision trust penalty per m/s
    private static final double ROTATION_WEIGHT = 0.10;   // Vision trust penalty per rad/s
    private static final double DISTANCE_WEIGHT = 0.08;   // Vision trust penalty per meter to tag
    private static final double VISION_BASE_FOM = 0.05;   // Base vision FOM (stationary, close to tag)
    private static final double ODOMETRY_BASE_FOM = 0.15; // Base odometry FOM
    private static final double ODOMETRY_DRIFT_PER_CYCLE = 0.002;  // Drift accumulation per 20ms cycle
    private static final double MAX_ODOMETRY_DRIFT = 0.5; // Cap on accumulated drift

    private final CommandSwerveDrivetrain drivetrain;
    private final Alert[] disconnectedAlerts = new Alert[CAMERAS.length];
    private final long[] lastUpdateTimestamps = new long[CAMERAS.length];
    private double accumulatedOdometryDrift = 0.0;

    public Vision(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;
        for (int i = 0; i < CAMERAS.length; i++) {
            disconnectedAlerts[i] = new Alert(
                "Vision camera " + CAMERAS[i] + " disconnected", AlertType.kError);
        }
    }

    @Override
    public void periodic() {
        var state = drivetrain.getState();
        double linearSpeed = Math.hypot(state.Speeds.vxMetersPerSecond, state.Speeds.vyMetersPerSecond);
        double rotationSpeed = Math.abs(state.Speeds.omegaRadiansPerSecond);

        accumulatedOdometryDrift = Math.min(accumulatedOdometryDrift + ODOMETRY_DRIFT_PER_CYCLE, MAX_ODOMETRY_DRIFT);

        PoseEstimate bestMT1 = null;
        PoseEstimate bestMT2 = null;
        String bestCameraMT1 = null;
        String bestCameraMT2 = null;

        for (int i = 0; i < CAMERAS.length; i++) {
            String cam = CAMERAS[i];

            boolean connected = checkConnection(cam, i);
            disconnectedAlerts[i].set(!connected);
            if (!connected) continue;

            LimelightHelpers.SetIMUMode(cam, DriverStation.isEnabled() ? 4 : 1);
            LimelightHelpers.SetRobotOrientation(cam, state.Pose.getRotation().getDegrees(), 0, 0, 0, 0, 0);

            PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cam);
            if (mt2 != null && mt2.tagCount > 0 && !shouldRejectMT2(mt2)) {
                if (bestMT2 == null || mt2.avgTagDist < bestMT2.avgTagDist) {
                    bestMT2 = mt2;
                    bestCameraMT2 = cam;
                }
            }

            PoseEstimate mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue(cam);
            if (mt1 != null && mt1.tagCount > 0 && !shouldRejectMT1(mt1)) {
                if (bestMT1 == null || mt1.avgTagDist < bestMT1.avgTagDist) {
                    bestMT1 = mt1;
                    bestCameraMT1 = cam;
                }
            }
        }

        if (bestMT1 != null) {
            processMT1(bestMT1);
            DogLog.log("Vision/MT1Camera", bestCameraMT1);
        }

        if (bestMT2 != null) {
            applyMT2(bestMT2, bestCameraMT2, linearSpeed, rotationSpeed);
        }

        DogLog.log("Vision/OdometryFOM", ODOMETRY_BASE_FOM + accumulatedOdometryDrift);
    }

    private void processMT1(PoseEstimate est) {
        double angularStdDev = ANGULAR_STD_DEV_BASE * est.avgTagDist / est.tagCount;
        angularStdDev = Math.max(0.01, Math.min(angularStdDev, 1.0));

        drivetrain.addVisionMeasurement(est.pose, est.timestampSeconds,
            VecBuilder.fill(INFINITE_STD_DEV, INFINITE_STD_DEV, angularStdDev));
    }

    private void applyMT2(PoseEstimate est, String cam, double linearSpeed, double rotationSpeed) {
        double visionFOM = VISION_BASE_FOM +
            (linearSpeed * SPEED_WEIGHT + rotationSpeed * ROTATION_WEIGHT + est.avgTagDist * DISTANCE_WEIGHT);
        double odometryFOM = ODOMETRY_BASE_FOM + accumulatedOdometryDrift;
        double trustRatio = visionFOM / (visionFOM + odometryFOM);

        double linearStdDev = LINEAR_STD_DEV_BASE * est.avgTagDist * (0.3 + trustRatio * 2.8);
        linearStdDev = Math.max(0.01, Math.min(linearStdDev, 2.0));

        if (visionFOM < odometryFOM * 0.5) {
            accumulatedOdometryDrift = 0.0;
        } else if (visionFOM < odometryFOM * 0.8) {
            accumulatedOdometryDrift = Math.max(0, accumulatedOdometryDrift - 0.1);
        }

        drivetrain.addVisionMeasurement(est.pose, est.timestampSeconds,
            VecBuilder.fill(linearStdDev, linearStdDev, INFINITE_STD_DEV));

        DogLog.log("Vision/BestCamera", cam);
        DogLog.log("Vision/Pose", est.pose);
        DogLog.log("Vision/AvgTagDist", est.avgTagDist);
        DogLog.log("Vision/VisionFOM", visionFOM);
        DogLog.log("Vision/TrustRatio", trustRatio);
        DogLog.log("Vision/LinearStdDev", linearStdDev);
    }

    private boolean checkConnection(String cam, int idx) {
        long currentTime = RobotController.getFPGATime();
        if (LimelightHelpers.getLatency_Pipeline(cam) > 0) {
            lastUpdateTimestamps[idx] = currentTime;
        }
        return (currentTime - lastUpdateTimestamps[idx]) / 1000 < 250;
    }

    private boolean shouldRejectMT2(PoseEstimate est) {
        return isAmbiguous(est) || est.avgTagDist > MAX_TAG_DISTANCE_MT2 || isOutsideField(est.pose);
    }

    private boolean shouldRejectMT1(PoseEstimate est) {
        return isAmbiguous(est) || est.avgTagDist > MAX_TAG_DISTANCE_MT1 || isOutsideField(est.pose);
    }

    private boolean isAmbiguous(PoseEstimate est) {
        return est.tagCount == 1 && est.rawFiducials.length > 0
            && est.rawFiducials[0].ambiguity > MAX_AMBIGUITY;
    }

    private boolean isOutsideField(Pose2d pose) {
        return pose.getX() < -0.5 || pose.getX() > aprilTagLayout.getFieldLength() + 0.5
            || pose.getY() < -0.5 || pose.getY() > aprilTagLayout.getFieldWidth() + 0.5;
    }
}
