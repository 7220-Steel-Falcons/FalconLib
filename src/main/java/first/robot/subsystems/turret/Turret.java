package first.robot.subsystems.turret;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import static first.robot.subsystems.turret.TurretConstants.*;

import first.robot.util.ShotCalc;

import java.util.Arrays;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Points the shooter at a field position by rotating on top of the robot.
 * Angles are in degrees, robot-relative: 0 = facing the front of the robot, positive = counterclockwise.
 */
public class Turret extends SubsystemBase {
  public enum State {
    STOP,
    CENTER,
    TARGET1,
    TARGET2
  }

  private final Supplier<Pose2d> robotPose;
  private final TalonFX motor;
  private final MotionMagicVoltage request = new MotionMagicVoltage(0).withSlot(0);
  private State currentState = State.STOP;
  private double angleTarget = 0; // degrees, robot-relative
  private double angle = 0; // degrees, read once per loop
  private Pose2d targetPose = new Pose2d(); // velocity-compensated target being tracked
  private Rotation2d fieldAngle = new Rotation2d(); // field-relative direction from the turret to the target

  // The gains last sent to the motor, so tuning changes can be re-applied while running
  private double[] appliedGains;

  public Turret(Supplier<Pose2d> robotPose) {
    this.robotPose = robotPose;
    motor = new TalonFX(motor1, canBus);
    var cfg = new TalonFXConfiguration();

    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    cfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    cfg.Feedback.SensorToMechanismRatio = gear_ratio.getAsDouble();

    cfg.CurrentLimits.SupplyCurrentLimit = supply_current_limit.getAsDouble();
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.CurrentLimits.StatorCurrentLimit = stator_current_limit.getAsDouble();
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;

    // Soft limits keep the turret from winding up its cables. Positions are in turret rotations.
    cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = max_angle.getAsDouble() / 360.0;
    cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = min_angle.getAsDouble() / 360.0;

    motor.getConfigurator().apply(cfg);
    applyGains();
    motor.setPosition(0); // assumes the turret starts centered
  }

  private double[] readGains() {
    return new double[] {
      kS.getAsDouble(), kV.getAsDouble(), kP.getAsDouble(), kD.getAsDouble(),
      cruise_velocity.getAsDouble(), acceleration.getAsDouble()
    };
  }

  /** Sends the current tunable gains and motion profile to the motor. Safe to call while running. */
  private void applyGains() {
    appliedGains = readGains();
    motor.getConfigurator().apply(new Slot0Configs()
        .withKS(appliedGains[0])
        .withKV(appliedGains[1])
        .withKP(appliedGains[2])
        .withKD(appliedGains[3]));
    motor.getConfigurator().apply(new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(appliedGains[4])
        .withMotionMagicAcceleration(appliedGains[5]));
  }

  /** Sets the desired turret state. */
  public void setState(State state) {
    currentState = state;
  }

  /** Returns the current turret state. */
  public State getState() {
    return currentState;
  }

  /** Returns true when the turret is within tolerance of its target angle. */
  public boolean atAngle() {
    return currentState != State.STOP && Math.abs(angle - angleTarget) <= angle_tolerance.getAsDouble();
  }

  /** Treats the turret's current position as straight ahead. */
  public void zero() {
    motor.setPosition(0);
  }

  /** Applies motor control based on the current state. Called by the scheduler. */
  @Override
  public void periodic() {
    if (!Arrays.equals(readGains(), appliedGains)) {
      applyGains();
    }
    angle = motor.getPosition().getValueAsDouble() * 360.0;

    switch (currentState) {
      case STOP -> motor.stopMotor();
      case CENTER -> goTo(0);
      case TARGET1 -> goTo(angleToTarget(target1_x.getAsDouble(), target1_y.getAsDouble()));
      case TARGET2 -> goTo(angleToTarget(target2_x.getAsDouble(), target2_y.getAsDouble()));
      case null -> {}
    }
    logState();
  }

  /** Commands the turret to a robot-relative angle in degrees. */
  private void goTo(double degrees) {
    angleTarget = degrees;
    motor.setControl(request.withPosition(angleTarget / 360.0));
  }

  /** Returns the robot-relative angle in degrees that points the turret at the given field position. */
  private double angleToTarget(double x, double y) {
    Pose2d pose = robotPose.get();

    // Velocity-compensated target, so the turret leads shots while the robot is moving
    targetPose = ShotCalc.getInstance().getVirtualTarget(new Pose2d(x, y, Rotation2d.ZERO));

    // The turret's spot on the field: robot position plus the turret offset rotated by the robot heading
    Translation2d turretOnField = pose.getTranslation().plus(
        new Translation2d(turret_offset_x.getAsDouble(), turret_offset_y.getAsDouble())
            .rotateBy(pose.getRotation()));

    // getAngle() returns an Optional in 2027 (the angle is undefined when the turret is exactly on
    // the target), so keep the last angle in that case
    fieldAngle = targetPose.getTranslation().minus(turretOnField).getAngle().orElse(fieldAngle);
    return fitToRange(fieldAngle.minus(pose.getRotation()).getDegrees());
  }

  /**
   * Picks the equivalent angle (the angle, +360, or -360) that is inside the turret's range and
   * closest to where the turret is now, so it never takes the long way around when a shorter one exists.
   * If none is in range, it clamps to the nearest limit.
   */
  private double fitToRange(double degrees) {
    double min = min_angle.getAsDouble();
    double max = max_angle.getAsDouble();

    double best = Math.max(min, Math.min(max, degrees));
    double bestDistance = Math.abs(best - angle);  // was Double.MAX_VALUE
    for (double candidate : new double[] {degrees, degrees + 360.0, degrees - 360.0}) {
      double distance = Math.abs(candidate - angle);
      if (candidate >= min && candidate <= max && distance < bestDistance) {
        best = candidate;
        bestDistance = distance;
      }
    }
    return best;
  }

  /** Logs angle, target, and electrical data to AdvantageKit Logger. */
  public void logState() {
    Logger.recordOutput("Subsystems/Turret/State", currentState.name());
    Logger.recordOutput("Subsystems/Turret/Angle", angle);
    Logger.recordOutput("Subsystems/Turret/AngleTarget", angleTarget);
    Logger.recordOutput("Subsystems/Turret/AtAngle", atAngle());
    Logger.recordOutput("Subsystems/Turret/TargetPose", targetPose);
    Logger.recordOutput("Subsystems/Turret/FieldAngleToTargetDegrees", fieldAngle.getDegrees());
    Logger.recordOutput("Subsystems/Turret/Velocity", motor.getVelocity().getValueAsDouble());
    Logger.recordOutput("Subsystems/Turret/SupplyCurrent", motor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput("Subsystems/Turret/StatorCurrent", motor.getStatorCurrent().getValueAsDouble());
    Logger.recordOutput("Subsystems/Turret/Voltage", motor.getMotorVoltage().getValueAsDouble());
  }
}