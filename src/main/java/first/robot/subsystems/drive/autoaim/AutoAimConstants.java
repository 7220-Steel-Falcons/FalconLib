package first.robot.subsystems.drive.autoaim;

import first.robot.util.LoggedTunableNumber;
import static first.robot.util.LoggedTunableNumber.tune;

public final class AutoAimConstants {
  private AutoAimConstants() {}

  // ---- Heading controller (from DriveConstants.rotationController: PID 1.4, 0, 0) ----
  public static final LoggedTunableNumber rotation_kP = tune("AutoAim/rotation_kP", 1.4);
  public static final LoggedTunableNumber rotation_kI = tune("AutoAim/rotation_kI", 0.0);
  public static final LoggedTunableNumber rotation_kD = tune("AutoAim/rotation_kD", 0.0);

  // Controller output is multiplied by this (DriveConstants.maxAngularRate = 1 rotation/s).
  public static final LoggedTunableNumber max_angular_rate = tune("AutoAim/max_angular_rate", 2 * Math.PI); // rad/s

  // DriveConstants.epsilonAngleToGoal was 0 degrees, so the old brake effectively never fired.
  // Raise this (for example 2.0) if you want the wheels to lock once aimed.
  public static final LoggedTunableNumber angle_tolerance = tune("AutoAim/angle_tolerance", 0.0); // degrees

  // DriveConstants.stickDeadband
  public static final LoggedTunableNumber stick_deadband = tune("AutoAim/stick_deadband", 0.1);

  // 0 = robot front points at the target (what the old code did).
  public static final LoggedTunableNumber heading_offset = tune("AutoAim/heading_offset", 0.0); // degrees

  // The old code had no hold-still zone, so this is tiny.
  public static final LoggedTunableNumber min_distance = tune("AutoAim/min_distance", 0.001); // meters

  // Shooter position relative to the robot center (robot coordinates: x forward, y left).
  // From DriveConstants.shooterTransform (0 inches forward, shooterSideOffset = 0 inches sideways).
  public static final LoggedTunableNumber shooter_offset_x = tune("AutoAim/shooter_offset_x", 0.0); // meters
  public static final LoggedTunableNumber shooter_offset_y = tune("AutoAim/shooter_offset_y", 0.0); // meters

  // Field size used to flip red-side targets for the blue alliance (2026 field, rotational symmetry,
  // same as PathPlanner's FlippingUtil).
  public static final double field_length = 16.541; // meters
  public static final double field_width = 8.069;   // meters

  // Target 1 = hub, stored as the RED alliance position (flipped automatically when on blue).
  public static final LoggedTunableNumber target1_red_x = tune("AutoAim/target1_red_x", 11.921); // meters
  public static final LoggedTunableNumber target1_red_y = tune("AutoAim/target1_red_y", 4.027);  // meters

  // Target 2 = left ferry, stored as the RED alliance position (flipped automatically when on blue).
  public static final LoggedTunableNumber target2_red_x = tune("AutoAim/target2_red_x", 16.0); // meters
  public static final LoggedTunableNumber target2_red_y = tune("AutoAim/target2_red_y", 1.0);  // meters

  // Multiplier on driver translation while aiming. Old code: hub 0.225, ferries 1.0.
  public static final LoggedTunableNumber target1_lateral_scale = tune("AutoAim/target1_lateral_scale", 0.225);
  public static final LoggedTunableNumber target2_lateral_scale = tune("AutoAim/target2_lateral_scale", 1.0);
}