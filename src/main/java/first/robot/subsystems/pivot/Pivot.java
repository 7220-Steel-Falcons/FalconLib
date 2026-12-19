package first.robot.subsystems.pivot;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import static first.robot.subsystems.pivot.PivotConstants.*;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;

public class Pivot extends SubsystemBase {
  public enum State {
    STOWED,
    TARGET1
  }

  private final TalonFX motor;
  private final MotionMagicVoltage request = new MotionMagicVoltage(0);
  private State currentState = State.STOWED;
  private double positionTarget = stowed.getAsDouble();
  private double position = 0; // pivot rotations, read once per loop

  // The gains last sent to the motor, so tuning changes can be re-applied while running
  private double[] appliedGains;

  public Pivot() {
    motor = new TalonFX(motor1, canBus);
    var cfg = new TalonFXConfiguration();

    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    cfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    cfg.Feedback.SensorToMechanismRatio = gear_ratio.getAsDouble();

    cfg.CurrentLimits.SupplyCurrentLimit = supply_current_limit.getAsDouble();
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.CurrentLimits.StatorCurrentLimit = stator_current_limit.getAsDouble();
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;

    motor.getConfigurator().apply(cfg);
    applyGains();
    motor.setPosition(stowed.getAsDouble()); // assumes the pivot starts stowed
  }

  private double[] readGains() {
    return new double[] {
      kG.getAsDouble(), kV.getAsDouble(), kP.getAsDouble(),
      cruise_velocity.getAsDouble(), acceleration.getAsDouble()
    };
  }

  /** Sends the current tunable gains and motion profile to the motor. Safe to call while running. */
  private void applyGains() {
    appliedGains = readGains();
    motor.getConfigurator().apply(new Slot0Configs()
        .withGravityType(GravityTypeValue.Arm_Cosine)
        .withKG(appliedGains[0])
        .withKV(appliedGains[1])
        .withKP(appliedGains[2]));
    motor.getConfigurator().apply(new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(appliedGains[3])
        .withMotionMagicAcceleration(appliedGains[4]));
  }

  /** Sets the desired pivot state. */
  public void setState(State state) {
    currentState = state;
  }

  /** Returns the current pivot state. */
  public State getState() {
    return currentState;
  }

  /** Returns true when the pivot is within tolerance of its target position. */
  public boolean atPosition() {
    return Math.abs(position - positionTarget) <= position_tolerance.getAsDouble();
  }

  /** Applies motor control based on the current state. Called by the scheduler. */
  @Override
  public void periodic() {
    if (!Arrays.equals(readGains(), appliedGains)) {
      applyGains();
    }
    position = motor.getPosition().getValueAsDouble();

    switch (currentState) {
      case STOWED -> positionTarget = stowed.getAsDouble();
      case TARGET1 -> positionTarget = target1.getAsDouble();
      case null -> {}
    }
    motor.setControl(request.withPosition(positionTarget));
    logState();
  }

  /** Logs current motor rotations and target to AdvantageKit Logger. */
  public void logState() {
    Logger.recordOutput("Subsystems/Pivot/Position", position);
    Logger.recordOutput("Subsystems/Pivot/MotorRotations", position * gear_ratio.getAsDouble());
    Logger.recordOutput("Subsystems/Pivot/PositionTarget", positionTarget);
    Logger.recordOutput("Subsystems/Pivot/MotorTarget", positionTarget * gear_ratio.getAsDouble());
    Logger.recordOutput("Subsystems/Pivot/AtPosition", atPosition());
    Logger.recordOutput("Subsystems/Pivot/CurrentState", currentState.toString());
    Logger.recordOutput("Subsystems/Pivot/SupplyCurrent", motor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput("Subsystems/Pivot/StatorCurrent", motor.getStatorCurrent().getValueAsDouble());
  }
}