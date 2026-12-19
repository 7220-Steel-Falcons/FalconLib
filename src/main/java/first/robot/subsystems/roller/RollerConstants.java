package first.robot.subsystems.roller;

import com.ctre.phoenix6.CANBus;

import first.robot.util.LoggedTunableNumber;
import static first.robot.util.LoggedTunableNumber.tune;

public final class RollerConstants {
  private RollerConstants() {}

  // Hardware
  public static final int motor1 = 12;
  // Steven, this is a placeholder for the CANBus name. Because the systemcore has multiple, you will have to ask me or my dad what number to put here for each subsystem.
  public static final CANBus canBus = new CANBus("");

  // Tunable constants
  public static final LoggedTunableNumber gear_ratio = tune("Roller/gear_ratio", 1.5);
  public static final LoggedTunableNumber intake_velocity = tune("Roller/intake_velocity", 10.0); // rot/s
  public static final LoggedTunableNumber outtake_velocity = tune("Roller/outtake_velocity", -10.0); // rot/s

  // Velocity gains (volts). Without these the VelocityVoltage request outputs 0 V and the roller never spins.
  // kV is roughly 0.12 V per motor rot/s for a Kraken X60, times the gear ratio, since this is per mechanism rot/s.
  public static final LoggedTunableNumber kS = tune("Roller/kS", 0.1);
  public static final LoggedTunableNumber kV = tune("Roller/kV", 0.18);
  public static final LoggedTunableNumber kP = tune("Roller/kP", 0.11);

  public static final LoggedTunableNumber supply_current_limit = tune("Roller/supply_current_limit", 40.0); // amps
  public static final LoggedTunableNumber stator_current_limit = tune("Roller/stator_current_limit", 80.0); // amps
}