package first.robot.subsystems.drive.autoaim;

import static first.robot.subsystems.drive.autoaim.AutoAimConstants.*;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

import first.robot.util.ShotCalc;

/**
 * Computes a rotation rate that turns the robot to face a field position, wherever it is driving.
 * The target is velocity-compensated by ShotCalc and the aim is measured from the shooter
 * rather than the robot center. It does not drive anything itself: Superstructure feeds this output
 * to the drivetrain while the driver keeps control of translation.
 *
 * The rate is computed on demand (once per loop) so the drivetrain never reads a stale value,
 * matching the old behavior of computing it the moment the request was built.
 */
public class AutoAim extends SubsystemBase {
  public enum State {
    IDLE,
    TARGET1, // hub
    TARGET2  // left ferry
  }

  private final Supplier<Pose2d> robotPose;
  private final BooleanSupplier isRedAlliance;
  private final PIDController thetaController = new PIDController(0, 0, 0);

  private State currentState = State.IDLE;
  private Pose2d targetPose = new Pose2d();        // the actual field target (alliance-corrected)
  private Pose2d virtualTargetPose = new Pose2d(); // velocity-compensated target we actually aim at
  private Rotation2d desiredHeading = new Rotation2d(); // field-relative heading that faces the target

  // Output for the drivetrain to apply
  private double rotationalRate = 0; // rad/s

  // True once the output has been computed in the current loop, so the PID only runs once per loop
  private boolean computedThisLoop = false;

  /**
   * @param robotPose supplies the current robot pose
   * @param isRedAlliance true when on the red alliance, e.g.
   *     () -> DriverStation.getAlliance().equals(Optional.of(Alliance.Red))
   */
  public AutoAim(Supplier<Pose2d> robotPose, BooleanSupplier isRedAlliance) {
    this.robotPose = robotPose;
    this.isRedAlliance = isRedAlliance;
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** Sets the desired auto aim state. */
  public void setState(State state) {
    if (state != currentState) {
      thetaController.reset();
      computedThisLoop = false; // force a fresh calculation for the new state
    }
    currentState = state;
  }

  /** Returns the current auto aim state. */
  public State getState() {
    return currentState;
  }

  /** Returns true when any aiming state is active. */
  public boolean isActive() {
    return currentState != State.IDLE;
  }

  /** Rotational rate in rad/s for the drivetrain to apply. Always up to date for this loop. */
  public double getRotationalRate() {
    updateIfNeeded();
    return rotationalRate;
  }

  /** Scale for the driver's translation inputs in the current state. */
  public double getLateralScale() {
    return switch (currentState) {
      case TARGET1 -> target1_lateral_scale.getAsDouble();
      case TARGET2 -> target2_lateral_scale.getAsDouble();
      default -> 1.0;
    };
  }

  /** Compensated distance in meters to the current target, or 0 when idle. */
  public double getShotDistance() {
    updateIfNeeded();
    if (currentState == State.IDLE) {
      return 0;
    }
    return ShotCalc.getInstance().getCompensatedDistance(targetPose);
  }

  /** Returns true when aiming and the robot heading is within tolerance of the target heading. */
  public boolean isAimed() {
    updateIfNeeded();
    if (currentState == State.IDLE) {
      return false;
    }
    double angleError = Math.abs(desiredHeading.minus(robotPose.get().getRotation()).getDegrees());
    return angleError <= angle_tolerance.getAsDouble();
  }

  /**
   * True when the drivetrain should lock the wheels: aimed and the driver sticks are idle.
   * Same condition as the old SwerveDriveBrake check.
   */
  public boolean shouldBrake(double stickX, double stickY) {
    return isAimed() && Math.hypot(stickX, stickY) < stick_deadband.getAsDouble();
  }

  /** Runs the calculation if it has not run yet this loop, then logs. Called by the scheduler. */
  @Override
  public void periodic() {
    updateIfNeeded();
    logState();
    computedThisLoop = false; // next loop must calculate again
  }

  /** Calculates drivetrain output based on the current state, at most once per loop. */
  private void updateIfNeeded() {
    if (computedThisLoop) {
      return;
    }
    computedThisLoop = true;

    switch (currentState) {
      case IDLE -> {
        rotationalRate = 0;
      }
      case TARGET1 -> {
        targetPose = fieldTarget(target1_red_x.getAsDouble(), target1_red_y.getAsDouble());
        aimAt(targetPose);
      }
      case TARGET2 -> {
        targetPose = fieldTarget(target2_red_x.getAsDouble(), target2_red_y.getAsDouble());
        aimAt(targetPose);
      }
      case null -> {} // 'case null' makes the compiler require a case for every state
    }
  }

  /** Red-side coordinates as-is on red, flipped across the field on blue (like the old getters). */
  private Pose2d fieldTarget(double redX, double redY) {
    if (isRedAlliance.getAsBoolean()) {
      return new Pose2d(redX, redY, Rotation2d.ZERO);
    }
    return new Pose2d(field_length - redX, field_width - redY, Rotation2d.ZERO);
  }

  /** Runs the heading PID so the shooter faces the (velocity-compensated) given target. */
  private void aimAt(Pose2d target) {
    Pose2d pose = robotPose.get();

    thetaController.setPID(
        rotation_kP.getAsDouble(), rotation_kI.getAsDouble(), rotation_kD.getAsDouble());

    virtualTargetPose = ShotCalc.getInstance().getVirtualTarget(target);

    // Aim from the shooter's position on the field, not the robot center
    Translation2d shooterPosition = pose.getTranslation().plus(
        new Translation2d(shooter_offset_x.getAsDouble(), shooter_offset_y.getAsDouble())
            .rotateBy(pose.getRotation()));

    double dx = virtualTargetPose.getX() - shooterPosition.getX();
    double dy = virtualTargetPose.getY() - shooterPosition.getY();

    // Effectively never triggers; just avoids an undefined direction when exactly on the target
    if (Math.hypot(dx, dy) < min_distance.getAsDouble()) {
      rotationalRate = 0;
      return;
    }

    // Direction from the shooter to the target, plus whichever side of the robot should face it
    desiredHeading = new Rotation2d(dx, dy).plus(Rotation2d.fromDegrees(heading_offset.getAsDouble()));

    // Same as the old: controller output scaled by max angular rate, no clamp
    rotationalRate =
        thetaController.calculate(pose.getRotation().getRadians(), desiredHeading.getRadians())
            * max_angular_rate.getAsDouble();
  }

  /** Logs the targets, heading, output, and aim status to AdvantageKit Logger. */
  public void logState() {
    Logger.recordOutput("Subsystems/AutoAim/State", currentState.name());
    Logger.recordOutput("Subsystems/AutoAim/TargetPose", targetPose);
    Logger.recordOutput("Subsystems/AutoAim/VirtualTargetPose", virtualTargetPose);
    Logger.recordOutput("Subsystems/AutoAim/DesiredHeadingDegrees", desiredHeading.getDegrees());
    Logger.recordOutput("Subsystems/AutoAim/RotationalRate", rotationalRate);
    Logger.recordOutput("Subsystems/AutoAim/LateralScale", getLateralScale());
    Logger.recordOutput("Subsystems/AutoAim/ShotDistance", getShotDistance());
    Logger.recordOutput("Subsystems/AutoAim/IsAimed", isAimed());
  }
}