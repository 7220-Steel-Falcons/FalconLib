package frc.robot.subsystems.Drive;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import static frc.robot.subsystems.Drive.DriveConstants.*;

/**
 * AutoAlign command that drives the robot to align with a target pose.
 */
public class AutoAlign extends Command {

  private final PIDController xCtrl, yCtrl, rotCtrl;
  private final Timer stopTimer = new Timer();
  private final CommandSwerveDrivetrain drivebase;
  private Pose2d targetPose;
  private final Boolean preferLeft;

  public AutoAlign(CommandSwerveDrivetrain drivebase, Pose2d targetPose) {
    this.drivebase = drivebase;
    this.targetPose = targetPose;
    this.preferLeft = null;
    addRequirements(drivebase);
    xCtrl = AUTO_ALIGN_X_CONTROLLER;
    yCtrl = AUTO_ALIGN_Y_CONTROLLER;
    rotCtrl = AUTO_ALIGN_ROT_CONTROLLER;
  }

  public AutoAlign(CommandSwerveDrivetrain drivebase, boolean preferLeft) {
    this.drivebase = drivebase;
    this.preferLeft = preferLeft;
    this.targetPose = null;
    addRequirements(drivebase);
    xCtrl = AUTO_ALIGN_X_CONTROLLER;
    yCtrl = AUTO_ALIGN_Y_CONTROLLER;
    rotCtrl = AUTO_ALIGN_ROT_CONTROLLER;
  }

  @Override
  public void initialize() {
    stopTimer.reset();
    stopTimer.start();

    if (preferLeft != null) {
      targetPose = preferLeft ? getLeftAlignPose(drivebase.getState().Pose) 
                              : getRightAlignPose(drivebase.getState().Pose);
    }

    xCtrl.setSetpoint(0); xCtrl.setTolerance(AUTO_ALIGN_X_TOL);
    yCtrl.setSetpoint(0); yCtrl.setTolerance(AUTO_ALIGN_Y_TOL);
    rotCtrl.setSetpoint(0); rotCtrl.setTolerance(AUTO_ALIGN_ROT_TOL);
  }

  @Override
  public void execute() {
    Pose2d curr = drivebase.getState().Pose;

    double ex = targetPose.getX() - curr.getX();
    double ey = targetPose.getY() - curr.getY();
    double angleErr = Math.atan2(Math.sin(targetPose.getRotation().getRadians() - curr.getRotation().getRadians()),
                                  Math.cos(targetPose.getRotation().getRadians() - curr.getRotation().getRadians()));

    Translation2d errRobot = new Translation2d(ex, ey).rotateBy(curr.getRotation().unaryMinus());

    drivebase.drive(new Translation2d(xCtrl.calculate(-errRobot.getX()), yCtrl.calculate(-errRobot.getY())), 
                    rotCtrl.calculate(-angleErr), false);

    if (!xCtrl.atSetpoint() || !yCtrl.atSetpoint() || !rotCtrl.atSetpoint()) stopTimer.reset();

    SmartDashboard.putNumber("AutoAlign/ex", ex);
    SmartDashboard.putNumber("AutoAlign/ey", ey);
    SmartDashboard.putBoolean("AutoAlign/AtSet", xCtrl.atSetpoint() && yCtrl.atSetpoint() && rotCtrl.atSetpoint());
  }

  @Override
  public void end(boolean interrupted) {
    drivebase.drive(new Translation2d(), 0, false);
  }

  @Override
  public boolean isFinished() {
    return stopTimer.hasElapsed(POSE_VALIDATION_TIME);
  }
}