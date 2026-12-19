// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.*;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;

import first.robot.subsystems.drive.TunerConstants;
import first.robot.subsystems.drive.CommandSwerveDrivetrain;
import first.robot.subsystems.pivot.Pivot;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.roller.Roller;
import first.robot.subsystems.shooter.Shooter;
import first.robot.subsystems.drive.autoalign.AutoAlign;
import first.robot.subsystems.drive.autoaim.AutoAim;
import first.robot.util.ShotCalc;
import first.robot.subsystems.superstructure.Superstructure;

public class RobotContainer {
    private final double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private final double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final SwerveTelemetry logger = new SwerveTelemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    // initialize subsystems
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public final Pivot pivot = new Pivot();
    public final Elevator elevator = new Elevator();
    public final Roller roller = new Roller();
    public final Shooter shooter = new Shooter();
    public final AutoAlign autoAlign = new AutoAlign(() -> drivetrain.getState().Pose);
    public final AutoAim autoAim = new AutoAim(
            () -> drivetrain.getState().Pose,
            () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED);
    public final Superstructure superstructure = new Superstructure(
            shooter, roller, pivot, autoAlign, autoAim, drivetrain,
            () -> -joystick.getLeftY() * MaxSpeed, // same driver translation as the default drive command
            () -> -joystick.getLeftX() * MaxSpeed);

    /* Path follower */
    private final Selectable<Command> autoChooser;

    public RobotContainer() {
        autoChooser = AutoBuilder.buildAutoChooser("Tests");
        Tunables.publish("Auto Mode", autoChooser);

        // Initialize ShotCalculator with drivetrain pose and velocity suppliers
        ShotCalc.getInstance().init(
            () -> drivetrain.getState().Pose,
            () -> drivetrain.getState().Velocity
        );

        configureBindings();

        // Warmup PathPlanner to avoid Java pauses
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        joystick.dpadUp().whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(0.5).withVelocityY(0))
        );
        joystick.dpadDown().whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(-0.5).withVelocityY(0))
        );

        // Run SysId routines when holding back (view)/start (menu) and X/Y.
        // Note that each routine should be run exactly once in a single log.
        joystick.view().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.FORWARD));
        joystick.view().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.REVERSE));
        joystick.menu().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.FORWARD));
        joystick.menu().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.REVERSE));

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        // Superstructure states: one big state machine that sets every mechanism at once, so
        // subsystems never need to be managed individually. Hold to run a state, release to end it.
        // Buttons are kept away from the SysId combos above (view/menu + X/Y).
        joystick.rightBumper().whileTrue(superstructure.holdState(Superstructure.State.EXAMPLE_STATE));
        joystick.dpadRight().whileTrue(superstructure.holdState(Superstructure.State.SHOOT_TARGET1));
        joystick.dpadLeft().whileTrue(superstructure.holdState(Superstructure.State.AUTO_ALIGN1));
        // Hold to turn toward the target while still driving with the left stick
        joystick.leftTrigger().whileTrue(superstructure.holdState(Superstructure.State.AUTO_AIM1));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}