package first.robot.subsystems.elevator;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import static first.robot.subsystems.elevator.ElevatorConstants.*;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;

public class Elevator extends SubsystemBase {
  public enum State {
    STOWED,
    TARGET1
  }

  private final TalonFX leader;
  private final TalonFX follower;
  private final MotionMagicVoltage request = new MotionMagicVoltage(0);
  private State currentState = State.STOWED;
  private double positionTarget = stowed.getAsDouble();
  private double position = 0; // drum rotations, read once per loop

  // The gains last sent to the leader, so tuning changes can be re-applied while running
  private double[] appliedGains;

  public Elevator() {
    leader = new TalonFX(motor1, canBus);
    follower = new TalonFX(motor2, canBus);

    // Shared settings. Gains only matter on the leader, since the follower copies its output.
    var cfg = new TalonFXConfiguration();

    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    cfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    cfg.Feedback.SensorToMechanismRatio = gear_ratio.getAsDouble();

    cfg.CurrentLimits.SupplyCurrentLimit = supply_current_limit.getAsDouble();
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.CurrentLimits.StatorCurrentLimit = stator_current_limit.getAsDouble();
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;

    leader.getConfigurator().apply(cfg);
    follower.getConfigurator().apply(cfg);
    applyGains();

    leader.setPosition(stowed.getAsDouble()); // assumes the elevator starts stowed

    // Set up following last, after the follower's configuration has been applied
    follower.setControl(new Follower(motor1, MotorAlignmentValue.Opposed));
  }

  private double[] readGains() {
    return new double[] {
      kG.getAsDouble(), kV.getAsDouble(), kP.getAsDouble(),
      cruise_velocity.getAsDouble(), acceleration.getAsDouble()
    };
  }

  /** Sends the current tunable gains and motion profile to the leader. Safe to call while running. */
  private void applyGains() {
    appliedGains = readGains();
    leader.getConfigurator().apply(new Slot0Configs()
        .withGravityType(GravityTypeValue.Elevator_Static)
        .withKG(appliedGains[0])
        .withKV(appliedGains[1])
        .withKP(appliedGains[2]));
    leader.getConfigurator().apply(new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(appliedGains[3])
        .withMotionMagicAcceleration(appliedGains[4]));
  }

  /** Sets the desired elevator state. */
  public void setState(State state) {
    currentState = state;
  }

  /** Returns the current elevator state. */
  public State getState() {
    return currentState;
  }

  /** Returns true when the elevator is within tolerance of its target position. */
  public boolean atPosition() {
    return Math.abs(position - positionTarget) <= position_tolerance.getAsDouble();
  }

  /** Applies motor control based on the current state. Called by the scheduler. */
  @Override
  public void periodic() {
    if (!Arrays.equals(readGains(), appliedGains)) {
      applyGains();
    }
    position = leader.getPosition().getValueAsDouble();

    switch (currentState) {
      case STOWED -> positionTarget = stowed.getAsDouble();
      case TARGET1 -> positionTarget = target1.getAsDouble();
      case null -> {}
    }
    leader.setControl(request.withPosition(positionTarget));
    logState();
  }

  /** Logs current motor rotations and target to AdvantageKit Logger. */
  public void logState() {
    Logger.recordOutput("Subsystems/Elevator/Position", position);
    Logger.recordOutput("Subsystems/Elevator/MotorRotations", position * gear_ratio.getAsDouble());
    Logger.recordOutput("Subsystems/Elevator/PositionTarget", positionTarget);
    Logger.recordOutput("Subsystems/Elevator/MotorTarget", positionTarget * gear_ratio.getAsDouble());
    Logger.recordOutput("Subsystems/Elevator/AtPosition", atPosition());
    Logger.recordOutput("Subsystems/Elevator/CurrentState", currentState.toString());
    Logger.recordOutput("Subsystems/Elevator/LeaderSupplyCurrent", leader.getSupplyCurrent().getValueAsDouble());
    Logger.recordOutput("Subsystems/Elevator/FollowerSupplyCurrent", follower.getSupplyCurrent().getValueAsDouble());
  }
}