package frc.robot.subsystems.Drive;

import edu.wpi.first.math.controller.PIDController;

/**
 * Minimal Drive constants required by AutoAlign.
 */
public final class DriveConstants {
  private DriveConstants() {}

  // How long all controllers must be at setpoint to finish
  public static final double POSE_VALIDATION_TIME = 0.3; // seconds


  public static final double AUTO_ALIGN_X_TOL = 0.01; // meters

  public static final double AUTO_ALIGN_Y_TOL = 0.01; // meters

  public static final double AUTO_ALIGN_ROT_TOL = 0.04; // radians

  // Shared PIDController instances for AutoAlign
  public static final PIDController AUTO_ALIGN_X_CONTROLLER =
      new PIDController(4, 0,0);
  public static final PIDController AUTO_ALIGN_Y_CONTROLLER =
      new PIDController(4, 0,0);
  public static final PIDController AUTO_ALIGN_ROT_CONTROLLER =
      new PIDController(4, 0,0);
  static {
    AUTO_ALIGN_X_CONTROLLER.setTolerance(AUTO_ALIGN_X_TOL);
    AUTO_ALIGN_Y_CONTROLLER.setTolerance(AUTO_ALIGN_Y_TOL);
    AUTO_ALIGN_ROT_CONTROLLER.setTolerance(AUTO_ALIGN_ROT_TOL);
    AUTO_ALIGN_ROT_CONTROLLER.enableContinuousInput(-Math.PI, Math.PI);
  }
} // to commit

