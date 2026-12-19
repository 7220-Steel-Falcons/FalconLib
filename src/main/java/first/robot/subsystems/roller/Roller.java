package first.robot.subsystems.roller;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import static first.robot.subsystems.roller.RollerConstants.*;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;

public class Roller extends SubsystemBase {
  public enum State {
    STOP,
    TARGET1,
    TARGET2
  }

  private final TalonFX motor;
  private final VelocityVoltage request = new VelocityVoltage(0).withSlot(0);
  private State currentState = State.STOP;
  private double velocityTarget = 0;

  // The gains last sent to the motor, so tuning changes can be re-applied while running
  private double[] appliedGains;

  public Roller() {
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

  /** Sets the desired roller state. */
  public void setState(State state) {
    currentState = state;
  }

  /** Returns the current roller state. */
  public State getState() {
    return currentState;
  }

  /** Applies motor control based on the current state. Called by the scheduler. */
  @Override
  public void periodic() {
    if (!Arrays.equals(readGains(), appliedGains)) {
      applyGains();
    }

    switch (currentState) {
      case STOP -> {
        velocityTarget = 0;
        motor.stopMotor();
      }
      case TARGET1 -> {
        velocityTarget = intake_velocity.getAsDouble();
        motor.setControl(request.withVelocity(velocityTarget));
      }
      case TARGET2 -> {
        velocityTarget = outtake_velocity.getAsDouble();
        motor.setControl(request.withVelocity(velocityTarget));
      }
      case null -> {}
    }
    logState();
  }

  /** Logs current motor velocity and state to AdvantageKit Logger. */
  public void logState() {
    double rollerVelocity = motor.getVelocity().getValueAsDouble();
    Logger.recordOutput("Subsystems/Roller/RollerVelocity", rollerVelocity);
    Logger.recordOutput("Subsystems/Roller/MotorVelocity", rollerVelocity * gear_ratio.getAsDouble());
    Logger.recordOutput("Subsystems/Roller/VelocityTarget", velocityTarget);
    Logger.recordOutput("Subsystems/Roller/MotorVelocityTarget", velocityTarget * gear_ratio.getAsDouble());
    Logger.recordOutput("Subsystems/Roller/State", currentState.name());
    Logger.recordOutput("Subsystems/Roller/SupplyCurrent", motor.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput("Subsystems/Roller/StatorCurrent", motor.getStatorCurrent().getValueAsDouble());
  }
}