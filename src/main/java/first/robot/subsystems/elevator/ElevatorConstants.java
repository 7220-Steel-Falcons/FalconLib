package first.robot.subsystems.elevator;

import com.ctre.phoenix6.CANBus;

import first.robot.util.LoggedTunableNumber;
import static first.robot.util.LoggedTunableNumber.tune;

public final class ElevatorConstants {
  private ElevatorConstants() {}

  // Hardware
  public static final int motor1 = 10; // leader
  public static final int motor2 = 11; // follower
  // Steven, this is a placeholder for the CANBus name. Because the systemcore has multiple, you will have to ask me or my dad what number to put here for each subsystem.
  public static final CANBus canBus = new CANBus("");

  // Tunable constants (positions are drum rotations)
  public static final LoggedTunableNumber gear_ratio = tune("Elevator/gear_ratio", 4.0);
  public static final LoggedTunableNumber stowed = tune("Elevator/stowed", 0.0);
  public static final LoggedTunableNumber target1 = tune("Elevator/target1", 0.25);
  public static final LoggedTunableNumber position_tolerance = tune("Elevator/position_tolerance", 0.01); // rotations
  public static final LoggedTunableNumber kG = tune("Elevator/kG", 0.3);
  public static final LoggedTunableNumber kV = tune("Elevator/kV", 8.0);
  public static final LoggedTunableNumber kP = tune("Elevator/kP", 60.0);
  public static final LoggedTunableNumber cruise_velocity = tune("Elevator/cruise_velocity", 0.5);
  public static final LoggedTunableNumber acceleration = tune("Elevator/acceleration", 1.0);
  public static final LoggedTunableNumber supply_current_limit = tune("Elevator/supply_current_limit", 40.0); // amps
  public static final LoggedTunableNumber stator_current_limit = tune("Elevator/stator_current_limit", 80.0); // amps
}