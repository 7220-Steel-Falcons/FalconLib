package frc.robot.subsystems.Drive;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;

public class AutoAlign extends Command {
  private final PIDController xController, yController, rotController;
  private final Timer stopTimer = new Timer();
  private final CommandSwerveDrivetrain drivebase;
  private final Pose2d targetPose;

  public AutoAlign(CommandSwerveDrivetrain drivebase, Pose2d targetPose) {
    this.drivebase = drivebase;
    this.targetPose = targetPose;

    // replace getRequirements() by declaring requirement here
    addRequirements(drivebase);

    xController =  DriveConstants.AUTO_ALIGN_X_CONTROLLER;
    yController = DriveConstants.AUTO_ALIGN_Y_CONTROLLER;
    rotController = DriveConstants.AUTO_ALIGN_ROT_CONTROLLER;
  }

  @Override
  public void initialize() {
    stopTimer.reset();
    stopTimer.start();

    // Drive controllers aim to drive the error to zero, so set setpoints to 0.
    xController.setSetpoint(0.0);
    xController.setTolerance(Constants.X_TOLERANCE_REEF_ALIGNMENT);

    yController.setSetpoint(0.0);
    yController.setTolerance(Constants.Y_TOLERANCE_REEF_ALIGNMENT);

    rotController.setSetpoint(0.0);
    rotController.setTolerance(Constants.ROT_TOLERANCE_REEF_ALIGNMENT);
  }

  @Override
  public void execute() {
    Pose2d current = drivebase.getState().Pose;

    // Compute error in field frame: target - current
    double ex = targetPose.getX() - current.getX();
    double ey = targetPose.getY() - current.getY();

    double angleError = targetPose.getRotation().getRadians() - current.getRotation().getRadians();
    // normalize angle error to [-pi, pi]
    angleError = Math.atan2(Math.sin(angleError), Math.cos(angleError));

    // Rotate field-frame XY error into robot frame (since drive(false) expects robot-relative)
    Translation2d errorField = new Translation2d(ex, ey);
    Translation2d errorRobot = errorField.rotateBy(current.getRotation().unaryMinus());

    double xErrRobot = errorRobot.getX();
    double yErrRobot = errorRobot.getY();

    // Fix inversion: pass negated errors into controllers because setpoint is 0.0
    double xSpeed = xController.calculate(-xErrRobot);
    double ySpeed = yController.calculate(-yErrRobot);
    double rotOut = rotController.calculate(-angleError);

    drivebase.drive(new Translation2d(xSpeed, ySpeed), rotOut, false);

    // reset stable timer if any PID not at setpoint
    if (!xController.atSetpoint() || !yController.atSetpoint() || !rotController.atSetpoint()) {
      stopTimer.reset();
    }

    SmartDashboard.putNumber("AutoAlign/ex", ex);
    SmartDashboard.putNumber("AutoAlign/ey", ey);
    SmartDashboard.putNumber("AutoAlign/angleError", angleError);
    SmartDashboard.putBoolean("AutoAlign/xAtSet", xController.atSetpoint());
    SmartDashboard.putBoolean("AutoAlign/yAtSet", yController.atSetpoint());
    SmartDashboard.putBoolean("AutoAlign/rotAtSet", rotController.atSetpoint());
  }

  @Override
  public void end(boolean interrupted) {
    drivebase.drive(new Translation2d(), 0.0, false);
  }

  @Override
  public boolean isFinished() {
    return stopTimer.hasElapsed(Constants.POSE_VALIDATION_TIME);
  }
}