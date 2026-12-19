package first.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import static first.robot.subsystems.shooter.ShooterConstants.*;

import first.robot.util.ShotCalc;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class Shooter extends SubsystemBase {
  public enum State {
    STOP,
    IDLE,
    TARGET1,
    TARGET2
  }

  private final TalonFX motor;
  private final VelocityVoltage request = new VelocityVoltage(0).withSlot(0);
  private State currentState = State.STOP;
  private double velocityTarget = 0;
  private double distanceToTarget = 0;
  private double measuredVelocity = 0; // rot/s, read once per loop

  // The gains last sent to the motor, so tuning changes can be re-applied while running
  private double[] appliedGains;

  public Shooter() {
    motor = new TalonFX(motor1, canBus);
    var cfg = new TalonFXConfiguration();

    cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    cfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    cfg.Feedback.SensorToMechanismRatio = gear_ratio.getAsDouble();
    cfg.Feedback.VelocityFilterTimeConstant = velocity_filter_time.getAsDouble();

    cfg.CurrentLimits.SupplyCurrentLimit = supply_current_limit.getAsDouble();
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.CurrentLimits.StatorCurrentLimit = stator_current_limit.getAsDouble();
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;

    motor.getConfigurator().apply(cfg);
    applyGains();
  }

  private double[] readGains() {
    return new double[] {kS.getAsDouble(), kV.getAsDouble(), kP.getAsDouble()};
  }

  /** Sends the current tunable gains to the motor. Only the gains, so it is safe to call while running. */
  private void applyGains() {
    appliedGains = readGains();
    motor.getConfigurator().apply(new Slot0Configs()
        .withKS(appliedGains[0])
        .withKV(appliedGains[1])
        .withKP(appliedGains[2]));
  }

  /** Sets the desired shooter state. */
  public void setState(State state) {
    currentState = state;
  }

  /** Returns the current shooter state. */
  public State getState() {
    return currentState;
  }

  /** Returns true when spinning up or at a target and within tolerance of the target velocity. */
  public boolean atSpeed() {
    return velocityTarget > 0
        && Math.abs(measuredVelocity - velocityTarget) <= velocity_tolerance.getAsDouble();
  }

  /** Applies motor control based on the current state. Called by the scheduler. */
  @Override
  public void periodic() {
    if (!Arrays.equals(readGains(), appliedGains)) {
      applyGains();
    }
    measuredVelocity = motor.getVelocity().getValueAsDouble();

    switch (currentState) {
      case STOP -> {
        velocityTarget = 0;
        motor.stopMotor();
      }
      case IDLE -> {
        velocityTarget = idle_velocity.getAsDouble();
        motor.setControl(request.withVelocity(velocityTarget));
      }
      case TARGET1 -> {
        distanceToTarget = distanceTo(target1_x.getAsDouble(), target1_y.getAsDouble());
        velocityTarget = target1VelocityMap.get(distanceToTarget);
        motor.setControl(request.withVelocity(velocityTarget));
      }
      case TARGET2 -> {
        distanceToTarget = distanceTo(target2_x.getAsDouble(), target2_y.getAsDouble());
        velocityTarget = target2VelocityMap.get(distanceToTarget);
        motor.setControl(request.withVelocity(velocityTarget));
      }
      case null -> {}
    }
    logState();
  }

  /** Returns the velocity-compensated distance in meters from the shooter to the given field position. */
  private double distanceTo(double x, double y) {
    return ShotCalc.getInstance().getCompensatedDistance(new Pose2d(x, y, Rotation2d.ZERO));
  }

  /** Logs velocity, target, distance, and electrical data to AdvantageKit Logger. */
  public void logState() {
    Logger.recordOutput("Subsystems/Shooter/ShooterVelocity", measuredVelocity);
    Logger.recordOutput("Subsystems/Shooter/MotorVelocity", measuredVelocity * gear_ratio.getAsDouble());
    Logger.recordOutput("Subsystems/Shooter/VelocityTarget", velocityTarget);
    Logger.recordOutput("Subsystems/Shooter/MotorVelocityTarget", velocityTarget * gear_ratio.getAsDouble());
    Logger.recordOutput("Subsystems/Shooter/DistanceToTarget", distanceToTarget);
    Logger.recordOutput("Subsystems/Shooter/AtSpeed", atSpeed());
    Logger.recordOutput("Subsystems/Shooter/State", currentState.name());
    Logger.recordOutput("Subsystems/Shooter/SupplyCurrent", motor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput("Subsystems/Shooter/StatorCurrent", motor.getStatorCurrent().getValueAsDouble());
    Logger.recordOutput("Subsystems/Shooter/Voltage", motor.getMotorVoltage().getValueAsDouble());
  }
}