package first.robot.subsystems.pivot;

import com.ctre.phoenix6.CANBus;

import first.robot.util.LoggedTunableNumber;
import static first.robot.util.LoggedTunableNumber.tune;

public final class PivotConstants {
  private PivotConstants() {}

  // Hardware
  public static final int motor1 = 9;
  // Steven, this is a placeholder for the CANBus name. Because the systemcore has multiple, you will have to ask me or my dad what number to put here for each subsystem.
  public static final CANBus canBus = new CANBus("");

  // Tunable constants (positions are pivot rotations, 0 = horizontal)
  public static final LoggedTunableNumber gear_ratio = tune("Pivot/gear_ratio", 50.0);
  public static final LoggedTunableNumber stowed = tune("Pivot/stowed", 0.0);
  public static final LoggedTunableNumber target1 = tune("Pivot/target1", 0.25);
  public static final LoggedTunableNumber position_tolerance = tune("Pivot/position_tolerance", 0.01); // rotations
  public static final LoggedTunableNumber kG = tune("Pivot/kG", 0.3);
  public static final LoggedTunableNumber kV = tune("Pivot/kV", 8.0);
  public static final LoggedTunableNumber kP = tune("Pivot/kP", 60.0);
  public static final LoggedTunableNumber cruise_velocity = tune("Pivot/cruise_velocity", 0.5);
  public static final LoggedTunableNumber acceleration = tune("Pivot/acceleration", 1.0);
  public static final LoggedTunableNumber supply_current_limit = tune("Pivot/supply_current_limit", 40.0); // amps
  public static final LoggedTunableNumber stator_current_limit = tune("Pivot/stator_current_limit", 80.0); // amps
}