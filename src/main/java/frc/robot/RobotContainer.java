// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.PS4Controller.Button;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.DriveSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.List;

/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();

  // The driver's controller
  XboxController m_driverController = new XboxController(OIConstants.kDriverControllerPort);

  public XboxController m_secondaryDriverController = new XboxController(OIConstants.kSecondaryDriverControllerPort);

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    // Configure the button bindings
    configureButtonBindings();

    // Configure default commands
    m_robotDrive.setDefaultCommand(
        // The left stick controls translation of the robot.
        // Turning is controlled by the X axis of the right stick.
        new RunCommand(
            () -> m_robotDrive.drive(
                -MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband),
                -MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband),
                -MathUtil.applyDeadband(m_driverController.getRightX(), OIConstants.kDriveDeadband),
                true),
            m_robotDrive));


  }


  /**
   * Use this method to define your button->command mappings. Buttons can be
   * created by
   * instantiating a {@link edu.wpi.first.wpilibj.GenericHID} or one of its
   * subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then calling
   * passing it to a
   * {@link JoystickButton}.
   */
  private void configureButtonBindings() {
    new JoystickButton(m_driverController, Button.kR1.value)
        .whileTrue(new RunCommand(
            () -> m_robotDrive.setX(),
            m_robotDrive));

    new JoystickButton(m_driverController, XboxController.Button.kStart.value)
        .onTrue(new InstantCommand(
            () -> m_robotDrive.zeroHeading(),
            m_robotDrive));

    //NEW BUTTONS ADDED BY USER FOR SECOND CONTROLLER

    /*new JoystickButton(m_secondaryDriverController, XboxController.Button.kRightBumper.value)
        .onTrue(new InstantCommand(
            () -> m_robotDrive.shooter(-0.90),
            m_robotDrive));
    new JoystickButton(m_secondaryDriverController, XboxController.Button.kRightBumper.value)
        .onFalse(new InstantCommand(
            () -> m_robotDrive.shooter(0),
            m_robotDrive));

    Trigger rightTrigger = new Trigger(() -> m_secondaryDriverController.getRightTriggerAxis() > 0.1);

    rightTrigger.whileTrue(new RunCommand(() -> {
        m_robotDrive.shooter(-1);
    }, m_robotDrive));
    rightTrigger.whileFalse(new RunCommand(() -> {
        m_robotDrive.shooter(0);
    }, m_robotDrive));*/

    Trigger upperDpad = new Trigger(() -> m_secondaryDriverController.getPOV() == 0);

    upperDpad.whileTrue(new RunCommand(() -> {
        m_robotDrive.shooter(-1);
    }, m_robotDrive));
    upperDpad.whileFalse(new RunCommand(() -> {
        m_robotDrive.shooter(0);
    }, m_robotDrive));

    Trigger rightDpad = new Trigger(() -> m_secondaryDriverController.getPOV() == 90);

    rightDpad.whileTrue(new RunCommand(() -> {
        m_robotDrive.shooter(-0.9);
    }, m_robotDrive));
    rightDpad.whileFalse(new RunCommand(() -> {
        m_robotDrive.shooter(0);
    }, m_robotDrive));

    Trigger downDpad = new Trigger(() -> m_secondaryDriverController.getPOV() == 180);

    downDpad.whileTrue(new RunCommand(() -> {
        m_robotDrive.shooter(-0.8);
    }, m_robotDrive));
    downDpad.whileFalse(new RunCommand(() -> {
        m_robotDrive.shooter(0);
    }, m_robotDrive));

    Trigger leftDpad = new Trigger(() -> m_secondaryDriverController.getPOV() == 270);

    leftDpad.whileTrue(new RunCommand(() -> {
        m_robotDrive.shooter(-0.7);
    }, m_robotDrive));
    leftDpad.whileFalse(new RunCommand(() -> {
        m_robotDrive.shooter(0);
    }, m_robotDrive));

    /*new JoystickButton(m_secondaryDriverController, XboxController.Button.kY.value)
        .whileFalse(new InstantCommand(
            () -> m_robotDrive.hopper(m_secondaryDriverController.getLeftY()),
            m_robotDrive));*/

    Trigger uppertrigger = new Trigger(() -> m_secondaryDriverController.getLeftY() > 0.1 || m_secondaryDriverController.getLeftY() < -0.1);

    uppertrigger.whileTrue(new RunCommand(() -> {
        m_robotDrive.hopper(m_secondaryDriverController.getLeftY());
    }, m_robotDrive));
    uppertrigger.whileFalse(new RunCommand(() -> {
        m_robotDrive.hopper(0);
    }, m_robotDrive));

    /*Trigger lowertrigger = new Trigger(() -> m_secondaryDriverController.getLeftY() < -0.1);

    lowertrigger.whileFalse(new RunCommand(() -> {
        m_robotDrive.hopper(m_secondaryDriverController.getLeftY());
    }, m_robotDrive));*/


    /*new JoystickButton(m_secondaryDriverController, XboxController.Axis.kLeftTrigger.value)
        .onTrue(new InstantCommand(
            () -> m_robotDrive.wheel(-1),
            m_robotDrive));
    new JoystickButton(m_secondaryDriverController, XboxController.Axis.kLeftTrigger.value)
        .onFalse(new InstantCommand(
            () -> m_robotDrive.wheel(0),
            m_robotDrive));*/

    Trigger leftTrigger = new Trigger(() -> m_secondaryDriverController.getLeftTriggerAxis() > 0.1);

    leftTrigger.whileTrue(new RunCommand(() -> {
        m_robotDrive.wheel(m_secondaryDriverController.getLeftTriggerAxis()*-1);
    }, m_robotDrive));
    leftTrigger.whileFalse(new RunCommand(() -> {
        m_robotDrive.wheel(0);
    }, m_robotDrive));

            
    //m_robotDrive.wheel(-1*m_secondaryDriverController.getLeftTriggerAxis());
    /*new JoystickButton(m_secondaryDriverController, XboxController.Axis.kLeftTrigger.value)
        .onTrue(new InstantCommand(
            () -> m_robotDrive.wheel(-1),
            m_robotDrive));*/


    new JoystickButton(m_secondaryDriverController, XboxController.Button.kB.value)
        .onTrue(new InstantCommand(
            () -> m_robotDrive.conveyor(1),
            m_robotDrive));
    new JoystickButton(m_secondaryDriverController, XboxController.Button.kB.value)
        .onFalse(new InstantCommand(
            () -> m_robotDrive.conveyor(0),
            m_robotDrive));

    new JoystickButton(m_secondaryDriverController, XboxController.Button.kA.value)
        .onTrue(new InstantCommand(
            () -> m_robotDrive.conveyor(-1),
            m_robotDrive));
    new JoystickButton(m_secondaryDriverController, XboxController.Button.kA.value)
        .onFalse(new InstantCommand(
            () -> m_robotDrive.conveyor(0),
            m_robotDrive));

            
    /*new JoystickButton(m_secondaryDriverController, XboxController.Axis.kLeftY.value)
        .onTrue(new InstantCommand(
            () -> m_robotDrive.hopper(1*m_secondaryDriverController.getLeftY()),
            m_robotDrive));
    new JoystickButton(m_secondaryDriverController, XboxController.Axis.kLeftY.value)
        .onFalse(new InstantCommand(
            () -> m_robotDrive.hopper(0),
            m_robotDrive));*/
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // Create config for trajectory
    TrajectoryConfig config = new TrajectoryConfig(
        AutoConstants.kMaxSpeedMetersPerSecond,
        AutoConstants.kMaxAccelerationMetersPerSecondSquared)
        // Add kinematics to ensure max speed is actually obeyed
        .setKinematics(DriveConstants.kDriveKinematics);

    // An example trajectory to follow. All units in meters.
    Trajectory exampleTrajectory = TrajectoryGenerator.generateTrajectory(
        // Start at the origin facing the +X direction
        new Pose2d(0, 0, new Rotation2d(0)),
        // Pass through these two interior waypoints, making an 's' curve path
        List.of(new Translation2d(1, 0), new Translation2d(1, 0)),
        // End 3 meters straight ahead of where we started, facing forward
        new Pose2d(1, 0, new Rotation2d(0)),
        config);

    var thetaController = new ProfiledPIDController(
        AutoConstants.kPThetaController, 0, 0, AutoConstants.kThetaControllerConstraints);
    thetaController.enableContinuousInput(-Math.PI, Math.PI);

    SwerveControllerCommand swerveControllerCommand = new SwerveControllerCommand(
        exampleTrajectory,
        m_robotDrive::getPose, // Functional interface to feed supplier
        DriveConstants.kDriveKinematics,

        // Position controllers
        new PIDController(AutoConstants.kPXController, 0, 0),
        new PIDController(AutoConstants.kPYController, 0, 0),
        thetaController,
        m_robotDrive::setModuleStates,
        m_robotDrive);

    // Reset odometry to the starting pose of the trajectory.
    m_robotDrive.resetOdometry(exampleTrajectory.getInitialPose());



    // Run path following command, then stop at the end.
    return new SequentialCommandGroup(swerveControllerCommand.andThen(() -> m_robotDrive.drive(0, 0, 0, false)), 
    new StartEndCommand(
        () -> m_robotDrive.hopper(-1),
        () -> m_robotDrive.hopper(0),
        m_robotDrive
    ).withTimeout(6)
    );
  }
}