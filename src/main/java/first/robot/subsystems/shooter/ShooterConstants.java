package first.robot.subsystems.shooter;

import com.ctre.phoenix6.CANBus;

import first.robot.util.LoggedTunableNumber;
import static first.robot.util.LoggedTunableNumber.tune;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

public final class ShooterConstants {
  private ShooterConstants() {}

  // Hardware (placeholder CAN ID, set to the real one)
  public static final int motor1 = 13;
  // Steven, this is a placeholder for the CANBus name. Because the systemcore has multiple, you will have to ask me or my dad what number to put here for each subsystem.
  public static final CANBus canBus = new CANBus("");

  // Tunable constants
  public static final LoggedTunableNumber gear_ratio = tune("Shooter/gear_ratio", 1.0);
  public static final LoggedTunableNumber kS = tune("Shooter/kS", 0.1);
  public static final LoggedTunableNumber kV = tune("Shooter/kV", 0.12);
  public static final LoggedTunableNumber kP = tune("Shooter/kP", 0.11);
  public static final LoggedTunableNumber velocity_tolerance = tune("Shooter/velocity_tolerance", 2.0); // rot/s
  public static final LoggedTunableNumber velocity_filter_time = tune("Shooter/velocity_filter_time", 0.02); // seconds
  public static final LoggedTunableNumber supply_current_limit = tune("Shooter/supply_current_limit", 40.0); // amps
  public static final LoggedTunableNumber stator_current_limit = tune("Shooter/stator_current_limit", 80.0); // amps
  public static final LoggedTunableNumber idle_velocity = tune("Shooter/idle_velocity", 20.0); // rot/s, pre-spin

  // Target 1 position on the field (meters). Flip for alliance if needed.
  public static final LoggedTunableNumber target1_x = tune("Shooter/target1_x", 4.0);
  public static final LoggedTunableNumber target1_y = tune("Shooter/target1_y", 4.0);

  // Target 2 position on the field (meters). Flip for alliance if needed.
  public static final LoggedTunableNumber target2_x = tune("Shooter/target2_x", 1.0);
  public static final LoggedTunableNumber target2_y = tune("Shooter/target2_y", 1.0);

  // Distance to target (m) -> shooter velocity (rot/s). Placeholder values, tune on the robot.
  public static final InterpolatingDoubleTreeMap target1VelocityMap = new InterpolatingDoubleTreeMap();
  public static final InterpolatingDoubleTreeMap target2VelocityMap = new InterpolatingDoubleTreeMap();

  // Shot compensation (used by ShotCalculator)
  public static final LoggedTunableNumber phase_delay = tune("Shooter/phase_delay", 0.02); // seconds
  public static final LoggedTunableNumber shooter_offset_x = tune("Shooter/shooter_offset_x", 0.0); // m, forward of robot center
  public static final LoggedTunableNumber shooter_offset_y = tune("Shooter/shooter_offset_y", 0.0); // m, left of robot center

  // Distance to target (m) -> game piece air time (s). Placeholder values, measure on the robot.
  public static final InterpolatingDoubleTreeMap airTimeMap = new InterpolatingDoubleTreeMap();

  static {
    target1VelocityMap.put(1.5, 30.0);
    target1VelocityMap.put(2.5, 40.0);
    target1VelocityMap.put(3.5, 50.0);
    target1VelocityMap.put(4.5, 60.0);

    target2VelocityMap.put(2.0, 25.0);
    target2VelocityMap.put(4.0, 40.0);
    target2VelocityMap.put(6.0, 55.0);

    airTimeMap.put(1.5, 0.45);
    airTimeMap.put(2.5, 0.60);
    airTimeMap.put(3.5, 0.75);
    airTimeMap.put(4.5, 0.90);
    airTimeMap.put(6.0, 1.10);
  }

  /** Returns the estimated air time in seconds for a shot of the given distance in meters. */
  public static double getAirTime(double distance) {
    return airTimeMap.get(distance);
  }
}