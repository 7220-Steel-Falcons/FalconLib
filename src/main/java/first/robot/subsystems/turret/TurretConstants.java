package first.robot.subsystems.turret;

import com.ctre.phoenix6.CANBus;

import first.robot.util.LoggedTunableNumber;
import static first.robot.util.LoggedTunableNumber.tune;

public final class TurretConstants {
  private TurretConstants() {}

  // Hardware
  public static final int motor1 = 22;
  // Steven, this is a placeholder for the CANBus name. Because the systemcore has multiple, you will have to ask me or my dad what number to put here for each subsystem.
  public static final CANBus canBus = new CANBus("");

  // Tunable constants. Angles are in degrees: 0 = turret facing the front of the robot, positive = counterclockwise.
  public static final LoggedTunableNumber gear_ratio = tune("Turret/gear_ratio", 12.5);
  public static final LoggedTunableNumber min_angle = tune("Turret/min_angle", -180.0); // degrees, applied to the motor's soft limits at startup
  public static final LoggedTunableNumber max_angle = tune("Turret/max_angle", 180.0); // degrees, applied to the motor's soft limits at startup
  public static final LoggedTunableNumber angle_tolerance = tune("Turret/angle_tolerance", 5.0); // degrees

  // Position gains (volts). These are the 2026 values.
  public static final LoggedTunableNumber kS = tune("Turret/kS", 0.0);
  public static final LoggedTunableNumber kV = tune("Turret/kV", 0.0);
  public static final LoggedTunableNumber kP = tune("Turret/kP", 200.0);
  public static final LoggedTunableNumber kD = tune("Turret/kD", 0.0);

  // Motion Magic profile (turret rot/s and rot/s^2). The 2026 values are so large that the profile
  // barely limits anything, so the turret just chases its target at the PID's pace. Lower them for a
  // smoother, rate-limited turret.
  public static final LoggedTunableNumber cruise_velocity = tune("Turret/cruise_velocity", 400.0);
  public static final LoggedTunableNumber acceleration = tune("Turret/acceleration", 500.0);

  public static final LoggedTunableNumber supply_current_limit = tune("Turret/supply_current_limit", 35.0); // amps
  public static final LoggedTunableNumber stator_current_limit = tune("Turret/stator_current_limit", 80.0); // amps

  // Where the turret sits relative to the robot center, in meters. 2026 values: 6.5 in forward, 5.5 in left.
  public static final LoggedTunableNumber turret_offset_x = tune("Turret/turret_offset_x", 0); // m, forward of robot center
  public static final LoggedTunableNumber turret_offset_y = tune("Turret/turret_offset_y", 0); // m, left of robot center

  // Target positions on the field (meters). Placeholder values (same as the shooter's targets),
  // keep them in sync with ShooterConstants. Flip for alliance if needed.
  public static final LoggedTunableNumber target1_x = tune("Turret/target1_x", 4.0);
  public static final LoggedTunableNumber target1_y = tune("Turret/target1_y", 4.0);
  public static final LoggedTunableNumber target2_x = tune("Turret/target2_x", 1.0);
  public static final LoggedTunableNumber target2_y = tune("Turret/target2_y", 1.0);
}