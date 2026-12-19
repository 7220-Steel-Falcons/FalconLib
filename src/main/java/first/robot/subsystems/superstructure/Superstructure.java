package first.robot.subsystems.superstructure;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import first.robot.subsystems.drive.CommandSwerveDrivetrain;
import first.robot.subsystems.drive.autoalign.AutoAlign;
import first.robot.subsystems.drive.autoaim.AutoAim;
import first.robot.subsystems.pivot.Pivot;
import first.robot.subsystems.roller.Roller;
import first.robot.subsystems.shooter.Shooter;

public class Superstructure extends SubsystemBase {
  public enum State {
    EXAMPLE_STATE,
    SHOOT_TARGET1,
    AUTO_ALIGN1,
    AUTO_AIM1,
  }

  private final Shooter shooter;
  private final Roller roller;
  private final Pivot pivot;
  private final AutoAlign autoAlign;
  private final AutoAim autoAim;
  private final CommandSwerveDrivetrain drivetrain;
  private final DoubleSupplier driveX; // driver's forward speed in m/s (operator perspective)
  private final DoubleSupplier driveY; // driver's left speed in m/s (operator perspective)
  private State currentState = null; // null when no state is being held

  // AutoAlign works in blue-origin field coordinates (the same frame as the pose estimate),
  // so ignore the operator perspective. Without this the robot drives the wrong way on red.
  private final SwerveRequest.FieldCentric alignRequest = new SwerveRequest.FieldCentric()
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
      .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.BlueAlliance);

  // AutoAim only sets the rotation. Translation comes from the driver, so this keeps the default
  // operator perspective, the same as the driver's normal drive request.
  private final SwerveRequest.FieldCentric aimRequest = new SwerveRequest.FieldCentric()
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

  public Superstructure(Shooter shooter, Roller roller, Pivot pivot, AutoAlign autoAlign, AutoAim autoAim,
      CommandSwerveDrivetrain drivetrain, DoubleSupplier driveX, DoubleSupplier driveY) {
    this.shooter = shooter;
    this.roller = roller;
    this.pivot = pivot;
    this.autoAlign = autoAlign;
    this.autoAim = autoAim;
    this.drivetrain = drivetrain;
    this.driveX = driveX;
    this.driveY = driveY;
  }

  /** Runs the given state while held, then runs its end behavior. Bind with whileTrue. */
  public Command holdState(State state) {
    Command hold = this.startEnd(() -> start(state), () -> end(state))
        .withName("Superstructure " + state.name());

    // The drive commands below require the drivetrain, so while they run they interrupt the
    // driver's default command instead of fighting it. AutoAlign and AutoAim compute their
    // outputs in their own periodic() every loop.
    if (state == State.AUTO_ALIGN1) {
      Command drive = drivetrain.applyRequest(() -> alignRequest
          .withVelocityX(autoAlign.getVelocityX())
          .withVelocityY(autoAlign.getVelocityY())
          .withRotationalRate(autoAlign.getRotationalRate()));
      return hold.alongWith(drive);
    }
    if (state == State.AUTO_AIM1) {
      Command drive = drivetrain.applyRequest(() -> aimRequest
          .withVelocityX(driveX.getAsDouble())
          .withVelocityY(driveY.getAsDouble())
          .withRotationalRate(autoAim.getRotationalRate()));
      return hold.alongWith(drive);
    }
    return hold;
  }

  /** What each subsystem does while the state is held. */
  private void start(State state) {
    currentState = state;
    switch (state) {
      case EXAMPLE_STATE -> {
        shooter.setState(Shooter.State.TARGET1);
        pivot.setState(Pivot.State.TARGET1);
        roller.setState(Roller.State.TARGET1);
      }
      case SHOOT_TARGET1 -> {
        shooter.setState(Shooter.State.TARGET1);
      }
      case AUTO_ALIGN1 -> {
        autoAlign.setState(AutoAlign.State.TARGET1);
      }
      case AUTO_AIM1 -> {
        autoAim.setState(AutoAim.State.TARGET1);
      }
      case null -> {} // 'case null' makes the compiler require a case for every state
    }
  }

  /** What each subsystem goes back to when the state ends. */
  private void end(State state) {
    currentState = null;
    switch (state) {
      case EXAMPLE_STATE -> {
        shooter.setState(Shooter.State.IDLE);
        pivot.setState(Pivot.State.STOWED);
        roller.setState(Roller.State.STOP);
      }
      case SHOOT_TARGET1 -> {
        shooter.setState(Shooter.State.IDLE);
      }
      case AUTO_ALIGN1 -> {
        autoAlign.setState(AutoAlign.State.IDLE);
      }
      case AUTO_AIM1 -> {
        autoAim.setState(AutoAim.State.IDLE);
      }
      case null -> {} // 'case null' makes the compiler require a case for every state
    }
  }

  @Override
  public void periodic() {
    Logger.recordOutput("Subsystems/Superstructure/State", currentState == null ? "NONE" : currentState.name());
  }
}