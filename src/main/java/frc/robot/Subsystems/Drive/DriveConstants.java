package frc.robot.subsystems.Drive;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.Optional;

/**
 * Drive constants including reef pose map and alliance-aware helpers.
 */
public final class DriveConstants {

  private DriveConstants() {}

  // AutoAlign tolerances
  public static final double POSE_VALIDATION_TIME = 0.3;
  public static final double AUTO_ALIGN_X_TOL = 0.001;
  public static final double AUTO_ALIGN_Y_TOL = 0.001;
  // rotation tolerance is now expressed in degrees
  public static final double AUTO_ALIGN_ROT_TOL = Math.toDegrees(0.004);

  // PID controllers for AutoAlign
  public static final PIDController AUTO_ALIGN_X_CONTROLLER = new PIDController(3, 0, 0.1);
  public static final PIDController AUTO_ALIGN_Y_CONTROLLER = new PIDController(3.25, 0, 0.1);
  public static final PIDController AUTO_ALIGN_ROT_CONTROLLER = new PIDController(3, 0, 0.1);

  static {
    AUTO_ALIGN_X_CONTROLLER.setTolerance(AUTO_ALIGN_X_TOL);
    AUTO_ALIGN_Y_CONTROLLER.setTolerance(AUTO_ALIGN_Y_TOL);
    AUTO_ALIGN_ROT_CONTROLLER.setTolerance(AUTO_ALIGN_ROT_TOL);
    // continuous input now in degrees (-180 to 180)
    AUTO_ALIGN_ROT_CONTROLLER.enableContinuousInput(-180.0, 180.0);
  }

  // Reef side with three poses
  public static final class ReefSide {
    public final Pose2d sidePose, leftTarget, rightTarget;
    public ReefSide(Pose2d sidePose, Pose2d leftTarget, Pose2d rightTarget) {
      this.sidePose = sidePose; this.leftTarget = leftTarget; this.rightTarget = rightTarget;
    }
  }

  // Reef side map (canonical blue alliance)
  public static final java.util.Map<String, ReefSide> REEF_MAP = java.util.Map.of(
    "SIDE_1", new ReefSide(new Pose2d(3.215, 4.017, Rotation2d.fromDegrees(0)),   new Pose2d(3.215, 4.168, Rotation2d.fromDegrees(0)),   new Pose2d(3.200, 3.867, Rotation2d.fromDegrees(0))),
    "SIDE_2", new ReefSide(new Pose2d(3.907, 2.936, Rotation2d.fromDegrees(60)),  new Pose2d(3.726, 3.011, Rotation2d.fromDegrees(60)),  new Pose2d(4.012, 2.845, Rotation2d.fromDegrees(60))),
    "SIDE_3", new ReefSide(new Pose2d(5.109, 2.936, Rotation2d.fromDegrees(120)),  new Pose2d(4.943, 2.845, Rotation2d.fromDegrees(120)),  new Pose2d(5.229, 3.011, Rotation2d.fromDegrees(120))),
    "SIDE_4", new ReefSide(new Pose2d(5.725, 4.017, Rotation2d.fromDegrees(180)),  new Pose2d(5.740, 3.837, Rotation2d.fromDegrees(180)),  new Pose2d(5.755, 4.198, Rotation2d.fromDegrees(180))),
    "SIDE_5", new ReefSide(new Pose2d(5.124, 5.099, Rotation2d.fromDegrees(-120)), new Pose2d(5.259, 5.024, Rotation2d.fromDegrees(-120)), new Pose2d(4.974, 5.174, Rotation2d.fromDegrees(-120))),
    "SIDE_6", new ReefSide(new Pose2d(3.862, 5.114, Rotation2d.fromDegrees(-60)), new Pose2d(4.012, 5.189, Rotation2d.fromDegrees(-60)), new Pose2d(3.726, 5.024, Rotation2d.fromDegrees(-60)))
  );

  // Reef center X for flipping (derived from blue→red measurement)
  private static final double REEF_CENTER_X = 8.76;

  // Alliance check
  private static boolean isRedAlliance() {
    Optional<Alliance> a = DriverStation.getAlliance();
    return a.isPresent() && a.get() == Alliance.Red;
  }

  // Flip pose to red alliance (X mirrored, rotation: -angle + 180)
  private static Pose2d toRed(Pose2d blue) {
    double newX = (REEF_CENTER_X * 2.0) - blue.getX();
    Rotation2d newRot = blue.getRotation().unaryMinus().plus(Rotation2d.fromDegrees(180));
    return new Pose2d(newX, blue.getY(), newRot);
  }

  // Get the blue-side pose for distance comparison
  private static Pose2d toBlue(Pose2d pose) {
    return isRedAlliance() ? toRed(pose) : pose;
  }

  // Find closest reef side to a pose (pose should be in blue coords)
  private static ReefSide findClosest(Pose2d poseBlue) {
    ReefSide closest = null;
    double best = Double.MAX_VALUE;
    for (ReefSide side : REEF_MAP.values()) {
      double d = Math.hypot(poseBlue.getX() - side.sidePose.getX(), poseBlue.getY() - side.sidePose.getY());
      if (d < best) { best = d; closest = side; }
    }
    return closest;
  }

  // Get target pose from reef side (flips left/right and converts to red if needed)
  private static Pose2d getTarget(Pose2d robotPose, boolean preferLeft) {
    Pose2d robotBlue = toBlue(robotPose);
    ReefSide side = findClosest(robotBlue);
    
    // On red, left/right are swapped
    boolean useLeft = isRedAlliance() ? !preferLeft : preferLeft;
    Pose2d target = useLeft ? side.leftTarget : side.rightTarget;
    
    return isRedAlliance() ? toRed(target) : target;
  }

  // --- Public API ---

  public static Pose2d getLeftAlignPose(Pose2d robotPose)  { return getTarget(robotPose, true); }
  public static Pose2d getRightAlignPose(Pose2d robotPose) { return getTarget(robotPose, false); }

  public static Pose2d getClosestSidePose(Pose2d robotPose) {
    Pose2d robotBlue = toBlue(robotPose);
    Pose2d target = findClosest(robotBlue).sidePose;
    return isRedAlliance() ? toRed(target) : target;
  }
}