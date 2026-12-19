package first.robot.subsystems.drive.autoalign;

import static first.robot.subsystems.drive.autoalign.AutoAlignConstants.*;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Computes field-relative drivetrain velocities that drive the robot to a target pose.
 * It does not drive anything itself: Superstructure feeds these outputs to the drivetrain.
 * The scheduler calls periodic() automatically, so nothing else should call it.
 */
public class AutoAlign extends SubsystemBase {
  public enum State {
    IDLE,
    TARGET1
  }

  private final Supplier<Pose2d> robotPose;
  private final PIDController translationController = new PIDController(0, 0, 0);
  private final PIDController thetaController = new PIDController(0, 0, 0);

  private State currentState = State.IDLE;
  private Pose2d targetPose = new Pose2d();

  // Field-relative output for the drivetrain to apply
  private double velocityX = 0; // m/s
  private double velocityY = 0; // m/s
  private double rotationalRate = 0; // rad/s

  public AutoAlign(Supplier<Pose2d> robotPose) {
    this.robotPose = robotPose;
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** Sets the desired auto align state. */
  public void setState(State state) {
    if (state != currentState) {
      translationController.reset();
      thetaController.reset();
    }
    currentState = state;
  }

  /** Returns the current auto align state. */
  public State getState() {
    return currentState;
  }

  /** Field-relative X velocity in m/s for the drivetrain to apply. */
  public double getVelocityX() {
    return velocityX;
  }

  /** Field-relative Y velocity in m/s for the drivetrain to apply. */
  public double getVelocityY() {
    return velocityY;
  }

  /** Rotational rate in rad/s for the drivetrain to apply. */
  public double getRotationalRate() {
    return rotationalRate;
  }

  /** Returns true when aligning and within tolerance of the target pose. */
  public boolean isAligned() {
    if (currentState == State.IDLE) {
      return false;
    }
    Pose2d pose = robotPose.get();
    double positionError = pose.getTranslation().getDistance(targetPose.getTranslation());
    double angleError = Math.abs(targetPose.getRotation().minus(pose.getRotation()).getDegrees());
    return positionError <= position_tolerance.getAsDouble()
        && angleError <= angle_tolerance.getAsDouble();
  }

  /** Calculates drivetrain output based on the current state. Called by the scheduler. */
  @Override
  public void periodic() {
    switch (currentState) {
      case IDLE -> {
        velocityX = 0;
        velocityY = 0;
        rotationalRate = 0;
      }
      case TARGET1 -> {
        targetPose = new Pose2d(
            target1_x.getAsDouble(),
            target1_y.getAsDouble(),
            Rotation2d.fromDegrees(target1_heading.getAsDouble()));
        alignTo(targetPose);
      }
      case null -> {} // 'case null' makes the compiler require a case for every state
    }
    logState();
  }

  /** Runs the translation PID toward the given pose, combining X and Y into one output vector. */
  private void alignTo(Pose2d target) {
    Pose2d pose = robotPose.get();

    translationController.setPID(translation_kP.getAsDouble(), 0, translation_kD.getAsDouble());
    thetaController.setPID(rotation_kP.getAsDouble(), 0, rotation_kD.getAsDouble());

    double maxTranslation = max_translation_speed.getAsDouble();
    double maxRotation = max_rotation_speed.getAsDouble();

    // Single PID on the distance to the target. calculate(measurement, setpoint) returns
    // kP * (setpoint - measurement), which is negative while we are away from the target,
    // so negate it to get a speed toward the target.
    double distanceError = pose.getTranslation().getDistance(target.getTranslation());
    double translationOutput = clamp(-translationController.calculate(distanceError, 0.0), maxTranslation);

    // Direction from current pose to target pose
    double dx = target.getX() - pose.getX();
    double dy = target.getY() - pose.getY();
    double angleToTarget = Math.atan2(dy, dx);

    velocityX = translationOutput * Math.cos(angleToTarget);
    velocityY = translationOutput * Math.sin(angleToTarget);
    rotationalRate = clamp(
        thetaController.calculate(pose.getRotation().getRadians(), target.getRotation().getRadians()),
        maxRotation);
  }

  private static double clamp(double value, double limit) {
    return Math.max(-limit, Math.min(limit, value));
  }

  /** Logs the target, output, and alignment status to AdvantageKit Logger. */
  public void logState() {
    Logger.recordOutput("Subsystems/AutoAlign/State", currentState.name());
    Logger.recordOutput("Subsystems/AutoAlign/TargetPose", targetPose);
    Logger.recordOutput("Subsystems/AutoAlign/VelocityX", velocityX);
    Logger.recordOutput("Subsystems/AutoAlign/VelocityY", velocityY);
    Logger.recordOutput("Subsystems/AutoAlign/RotationalRate", rotationalRate);
    Logger.recordOutput("Subsystems/AutoAlign/IsAligned", isAligned());
  }
}