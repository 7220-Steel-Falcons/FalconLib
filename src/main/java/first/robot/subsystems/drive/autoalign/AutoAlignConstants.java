package first.robot.subsystems.drive.autoalign;

import first.robot.util.LoggedTunableNumber;
import static first.robot.util.LoggedTunableNumber.tune;

public final class AutoAlignConstants {
  private AutoAlignConstants() {}

  // Tunable constants
  public static final LoggedTunableNumber translation_kP = tune("AutoAlign/translation_kP", 4.0);
  public static final LoggedTunableNumber translation_kD = tune("AutoAlign/translation_kD", 0.0);
  public static final LoggedTunableNumber rotation_kP = tune("AutoAlign/rotation_kP", 4.0);
  public static final LoggedTunableNumber rotation_kD = tune("AutoAlign/rotation_kD", 0.0);

  public static final LoggedTunableNumber max_translation_speed = tune("AutoAlign/max_translation_speed", 3.0); // m/s
  public static final LoggedTunableNumber max_rotation_speed = tune("AutoAlign/max_rotation_speed", 4.0); // rad/s

  public static final LoggedTunableNumber position_tolerance = tune("AutoAlign/position_tolerance", 0.05); // meters
  public static final LoggedTunableNumber angle_tolerance = tune("AutoAlign/angle_tolerance", 2.0); // degrees

  // Target 1 pose to drive to on the field. Placeholder values, flip for alliance if needed.
  public static final LoggedTunableNumber target1_x = tune("AutoAlign/target1_x", 3.0); // meters
  public static final LoggedTunableNumber target1_y = tune("AutoAlign/target1_y", 4.0); // meters
  public static final LoggedTunableNumber target1_heading = tune("AutoAlign/target1_heading", 0.0); // degrees
}