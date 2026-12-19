package first.robot.util;

import static first.robot.subsystems.shooter.ShooterConstants.*;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Centralized shot calculator that provides velocity-compensated virtual targets.
 * Call init() once from RobotContainer with the drivetrain's pose and robot-relative speeds.
 */
public class ShotCalc {
  private static ShotCalc instance;

  private Supplier<Pose2d> poseSupplier;
  private Supplier<ChassisVelocities> robotRelativeVelocitiesSupplier;

  private double lastCompensatedDistance = 0.0;

  private ShotCalc() {}

  public static ShotCalc getInstance() {
    if (instance == null) instance = new ShotCalc();
    return instance;
  }

  public void init(Supplier<Pose2d> poseSupplier, Supplier<ChassisVelocities> robotRelativeVelocitiesSupplier) {
    this.poseSupplier = poseSupplier;
    this.robotRelativeVelocitiesSupplier = robotRelativeVelocitiesSupplier;
  }

  /**
   * Takes a raw target pose and returns a velocity-compensated virtual target.
   * Accounts for:
   * - Phase delay (projects robot pose forward to compensate for processing latency)
   * - Robot velocity (iteratively offsets aim to lead the target based on air time)
   * - Shooter offset from robot center (rotational velocity cross-term)
   *
   * @param rawTarget The actual target position on the field
   * @return A compensated virtual target Pose2d that the shooter should track
   */
  public Pose2d getVirtualTarget(Pose2d rawTarget) {
    if (poseSupplier == null || robotRelativeVelocitiesSupplier == null) {
      throw new IllegalStateException("ShotCalculator.init() must be called before use");
    }

    Pose2d robotPose = poseSupplier.get();
    ChassisVelocities robotVelocities = robotRelativeVelocitiesSupplier.get();

    // Phase delay compensation: estimate where the robot will be
    double phaseDelay = phase_delay.getAsDouble();
    Pose2d estimatedPose = robotPose.transformBy(
        new Twist2d(
                robotVelocities.vx * phaseDelay,
                robotVelocities.vy * phaseDelay,
                robotVelocities.omega * phaseDelay)
            .exp());

    // Field-relative velocity
    double heading = robotPose.getRotation().getRadians();
    double fieldVx = robotVelocities.vx * Math.cos(heading) - robotVelocities.vy * Math.sin(heading);
    double fieldVy = robotVelocities.vx * Math.sin(heading) + robotVelocities.vy * Math.cos(heading);

    // Field-relative shooter velocity including rotational cross-term
    double robotAngle = estimatedPose.getRotation().getRadians();
    double shooterOffsetX = shooter_offset_x.getAsDouble();
    double shooterOffsetY = shooter_offset_y.getAsDouble();

    double shooterVelocityX = fieldVx
        - robotVelocities.omega * (shooterOffsetX * Math.sin(robotAngle) + shooterOffsetY * Math.cos(robotAngle));
    double shooterVelocityY = fieldVy
        + robotVelocities.omega * (shooterOffsetX * Math.cos(robotAngle) - shooterOffsetY * Math.sin(robotAngle));

    Translation2d target = rawTarget.getTranslation();
    Translation2d shooterPosition = estimatedPose
        .transformBy(new Transform2d(shooterOffsetX, shooterOffsetY, Rotation2d.ZERO))
        .getTranslation();

    // Iterative convergence: each iteration updates distance, which updates air time
    double distanceToTarget = target.getDistance(shooterPosition);
    Translation2d virtualTarget = target;

    for (int i = 0; i < 20; i++) {
      double airTime = getAirTime(distanceToTarget);

      // Offset the target to compensate for robot movement during flight
      virtualTarget = target.minus(new Translation2d(
          shooterVelocityX * airTime,
          shooterVelocityY * airTime));

      // Recalculate distance with the new virtual target
      double newDistance = virtualTarget.getDistance(shooterPosition);
      boolean converged = Math.abs(newDistance - distanceToTarget) < 1e-4;
      distanceToTarget = newDistance;
      if (converged) break;
    }

    lastCompensatedDistance = distanceToTarget;
    Pose2d virtualTargetPose = new Pose2d(virtualTarget, Rotation2d.ZERO);

    Logger.recordOutput("ShotCalculator/VirtualTargetPose", virtualTargetPose);
    Logger.recordOutput("ShotCalculator/CompensatedDistance", distanceToTarget);
    Logger.recordOutput("ShotCalculator/ShooterVelocityX", shooterVelocityX);
    Logger.recordOutput("ShotCalculator/ShooterVelocityY", shooterVelocityY);

    return virtualTargetPose;
  }

  /**
   * Returns the compensated distance from the shooter to a target, accounting for
   * phase delay and velocity. Recomputed on every call. Useful for shooter speed lookups.
   *
   * @param rawTarget The actual target position on the field
   * @return The compensated distance in meters
   */
  public double getCompensatedDistance(Pose2d rawTarget) {
    getVirtualTarget(rawTarget);
    return lastCompensatedDistance;
  }
}