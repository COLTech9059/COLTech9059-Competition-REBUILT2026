// Copyright (c) 2024-2026 Az-FIRST
// http://github.com/AZ-First
// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the AdvantageKit-License.md file
// at the root directory of this project.
//
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.Constants.Cameras.*;
import static frc.robot.Constants.OperatorConstants.*;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.SimCameras;
import frc.robot.FieldConstants.AprilTagLayoutType;
import frc.robot.commands.ClimberCommands;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.FlywheelCommands;
import frc.robot.commands.IntakeCommands;
import frc.robot.subsystems.accelerometer.Accelerometer;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIOEmpty;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.SwerveConstants;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelIO;
import frc.robot.subsystems.flywheel.FlywheelIOSim;
import frc.robot.subsystems.flywheel.FlywheelIOTalonFX;
import frc.robot.subsystems.imu.ImuIO;
import frc.robot.subsystems.imu.ImuIONavX;
import frc.robot.subsystems.imu.ImuIOPigeon2;
import frc.robot.subsystems.imu.ImuIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.vision.CameraSweepEvaluator;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.subsystems.vision.VisionLibrary.VisionHelpers;
import frc.robot.util.Alert;
import frc.robot.util.Alert.AlertType;
import frc.robot.util.GetJoystickValue;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.OverrideSwitches;
import frc.robot.util.RBSIEnum.AutoType;
import frc.robot.util.RBSIEnum.Mode;
import frc.robot.util.RBSIPowerMonitor;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.VisionSystemSim;

/** This is the location for defining robot hardware, commands, and controller button bindings. */
public class RobotContainer {

  /** Define the Driver and, optionally, the Operator/Co-Driver Controllers */
  // Replace with ``CommandPS4Controller`` or ``CommandJoystick`` if needed
  final CommandXboxController driverController = new CommandXboxController(0); // Main Driver

  final CommandXboxController operatorController = new CommandXboxController(1);

  final OverrideSwitches overrides = new OverrideSwitches(2); // Console toggle switches
  private BooleanSupplier climbSelector = () -> false;
  private DoubleSupplier flywheelVelocityRPM = () -> FLYWHEEL_MID_RPM;
  private double variableFlywheelRPM = 0;
  private Supplier<Integer> songSelector = () -> 0;

  // These two are needed for the Sweep evaluator for camera FOV simulation
  final CommandJoystick joystick3 = new CommandJoystick(3); //  Joystick for CamersSweepEvaluator
  private final CameraSweepEvaluator sweep;

  /** Declare the robot subsystems here ************************************ */
  // These are the "Active Subsystems" that the robot controls
  private final Drive m_drivebase;

  private final ImuIO m_imu;
  private final Flywheel m_flywheel;
  private final Intake m_intake = new Intake(new IntakeIOTalonFX());
  private final Climber m_climber = new Climber(new ClimberIOEmpty());

  // ... Add additional subsystems here (e.g., elevator, arm, etc.)

  // These are "Virtual Subsystems" that report information but have no motors
  @SuppressWarnings("unused")
  private final Accelerometer m_accel;

  @SuppressWarnings("unused")
  private final RBSIPowerMonitor m_power;

  @SuppressWarnings("unused")
  private final Vision m_vision;

  /** Dashboard inputs ***************************************************** */
  // AutoChoosers for both supported path planning types
  private final LoggedDashboardChooser<Command> autoChooserPathPlanner;

  private final AutoChooser autoChooserChoreo;
  private final AutoFactory autoFactoryChoreo;
  // Input estimated battery capacity (if full, use printed value)
  private final LoggedTunableNumber batteryCapacity =
      new LoggedTunableNumber("Battery Amp-Hours", 18.0);
  // EXAMPLE TUNABLE FLYWHEEL SPEED INPUT FROM DASHBOARD
  private final LoggedTunableNumber flywheelSpeedInput =
      new LoggedTunableNumber("Flywheel Speed", 1500.0);
  private final LoggedTunableNumber AprilTagTargetInput =
      new LoggedTunableNumber("AprilTag Target", 1.0);

  // Alerts
  private final Alert aprilTagLayoutAlert = new Alert("", AlertType.INFO);

  /**
   * Constructor for the Robot Container. This container holds subsystems, opertator interface
   * devices, and commands.
   */
  public RobotContainer() {

    // Instantiate Robot Subsystems based on RobotType
    switch (Constants.getMode()) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // YAGSL drivebase, get config from deploy directory

        // Get the IMU instance
        switch (SwerveConstants.kImuType) {
          case "pigeon2":
            m_imu = new ImuIOPigeon2();
            break;
          case "navx":
          case "navx_spi":
            m_imu = new ImuIONavX();
            break;
          default:
            throw new RuntimeException("Invalid IMU type");
        }

        m_drivebase = new Drive(m_imu);
        m_flywheel =
            new Flywheel(new FlywheelIOTalonFX()); // new Flywheel(new FlywheelIOTalonFX());
        m_vision =
            switch (Constants.getVisionType()) {
              case PHOTON ->
                  new Vision(
                      m_drivebase::addVisionMeasurement,
                      new VisionIOPhotonVision(camera0Name, robotToCamera0));
              // new VisionIOPhotonVision(camera2Name, robotToCamera2));
              case LIMELIGHT ->
                  new Vision(
                      m_drivebase::addVisionMeasurement,
                      new VisionIOLimelight(camera0Name, m_drivebase::getHeading),
                      new VisionIOLimelight(camera1Name, m_drivebase::getHeading));
              case NONE ->
                  new Vision(
                      m_drivebase::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
              default -> null;
            };
        m_accel = new Accelerometer(m_imu);
        sweep = null;
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        m_imu = new ImuIOSim();
        m_drivebase = new Drive(m_imu);
        m_flywheel = new Flywheel(new FlywheelIOSim() {});
        m_vision =
            new Vision(
                m_drivebase::addVisionMeasurement,
                new VisionIOPhotonVisionSim(camera0Name, robotToCamera0, m_drivebase::getPose),
                new VisionIOPhotonVisionSim(camera1Name, robotToCamera1, m_drivebase::getPose));
        m_accel = new Accelerometer(m_imu);

        // CameraSweepEvaluator Construct
        // 1) Create the vision simulation world
        VisionSystemSim visionSim = new VisionSystemSim("CameraSweepWorld");
        // 2) Add AprilTags (field layout)
        visionSim.addAprilTags(FieldConstants.aprilTagLayout);
        // 3) Create two simulated cameras
        // Create PhotonCamera objects (names must match VisionIOPhotonVisionSim)
        PhotonCamera camera1 = new PhotonCamera(camera0Name);
        PhotonCamera camera2 = new PhotonCamera(camera1Name);

        // Wrap them with simulation + properties (2026 API)
        PhotonCameraSim cam1 = new PhotonCameraSim(camera1, SimCameras.kSimCamera1Props);
        PhotonCameraSim cam2 = new PhotonCameraSim(camera2, SimCameras.kSimCamera2Props);

        // 4) Register cameras with the sim
        visionSim.addCamera(cam1, Transform3d.kZero);
        visionSim.addCamera(cam2, Transform3d.kZero);
        // 5) Create the sweep evaluator
        sweep = new CameraSweepEvaluator(visionSim, cam1, cam2);

        break;

      default:
        // Replayed robot, disable IO implementations
        m_imu = new ImuIOSim();
        m_drivebase = new Drive(m_imu);
        m_flywheel = new Flywheel(new FlywheelIO() {});
        m_vision =
            new Vision(m_drivebase::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        m_accel = new Accelerometer(m_imu);
        sweep = null;
        break;
    }

    // In addition to the initial battery capacity from the Dashbaord, ``RBSIPowerMonitor`` takes
    // all the non-drivebase subsystems for which you wish to have power monitoring; DO NOT
    // include ``m_drivebase``, as that is automatically monitored.
    m_power = new RBSIPowerMonitor(batteryCapacity, m_flywheel, m_intake);

    // Define Auto commands
    defineAutoCommands();

    // Set up the SmartDashboard Auto Chooser based on auto type
    switch (Constants.getAutoType()) {
      case MANUAL:
        // This is where the "Leave Auto" will go
        // ...
        // Set the others to null
        autoChooserPathPlanner = null;
        autoChooserChoreo = null;
        autoFactoryChoreo = null;
        break;

      case PATHPLANNER:
        autoChooserPathPlanner =
            new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
        // Set the others to null
        autoChooserChoreo = null;
        autoFactoryChoreo = null;
        break;

      case CHOREO:
        autoFactoryChoreo =
            new AutoFactory(
                m_drivebase::getPose, // A function that returns the current robot pose
                m_drivebase::resetOdometry, // A function that resets the current robot pose to the
                // provided Pose2d
                m_drivebase::followTrajectory, // The drive subsystem trajectory follower
                true, // If alliance flipping should be enabled
                m_drivebase // The drive subsystem
                );
        autoChooserChoreo = new AutoChooser();
        autoChooserChoreo.addRoutine("twoPieceAuto", this::twoPieceAuto);
        // Set the others to null
        autoChooserPathPlanner = null;
        break;

      default:
        // Then, throw the error
        throw new RuntimeException(
            "Incorrect AUTO type selected in Constants: " + Constants.getAutoType());
    }

    // Define SysIs Routines
    definesysIdRoutines();
    // Configure the button and trigger bindings
    configureBindings();
  }

  /** Use this method to define your Autonomous commands for use with PathPlanner / Choreo */
  private void defineAutoCommands() {

    NamedCommands.registerCommand(
        "Zero",
        Commands.runOnce(
            () ->
                m_drivebase.resetPose(
                    new Pose2d(m_drivebase.getPose().getTranslation(), Rotation2d.kZero)),
            m_drivebase));

    NamedCommands.registerCommand("Climb", ClimberCommands.retractClimber(m_climber, 0.4));

    NamedCommands.registerCommand(
        "Start Shoot", FlywheelCommands.setVelocity(m_flywheel, () -> 2800));

    NamedCommands.registerCommand(
        "Start Mid Shoot", FlywheelCommands.setVelocity(m_flywheel, () -> 3200));

    NamedCommands.registerCommand(
        "Start Far Shoot", FlywheelCommands.setVelocity(m_flywheel, () -> 3800));

    NamedCommands.registerCommand(
        "Start Uptake",
        FlywheelCommands.runFeed(m_flywheel, 0.9)
            .alongWith(IntakeCommands.runIntakeSpeed(m_intake, 0.6, 0.6)));

    NamedCommands.registerCommand("Stop Uptake", FlywheelCommands.stopFeed(m_flywheel));

    NamedCommands.registerCommand("Stop Shoot", FlywheelCommands.stop(m_flywheel));

    NamedCommands.registerCommand("Extend Intake", IntakeCommands.extendIntake(m_intake, 0.3));

    NamedCommands.registerCommand(
        "Start Intake", IntakeCommands.runIntakeSpeed(m_intake, 0.8, 0.7));

    NamedCommands.registerCommand("Stop Intake", IntakeCommands.stopIntake(m_intake));
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureBindings() {

    double invertX = -1; // 1, -1
    double invertY = -1; // 1, -1
    double invertTheta = -1; // 1, -1

    // Send the proper joystick input based on driver preference -- Set this in `Constants.java`
    GetJoystickValue driveStickY;
    GetJoystickValue driveStickX;
    GetJoystickValue turnStickX;

    /*****DRIVER CONTROLS*****/
    switch (OperatorConstants.kDriveStyle) {
      case GAMER:
        driveStickY = driverController::getRightY;
        driveStickX = driverController::getRightX;
        turnStickX = driverController::getLeftX;
        break;
      default: // Includes case TANK
        driveStickY = driverController::getLeftY;
        driveStickX = driverController::getLeftX;
        turnStickX = driverController::getRightX;
    }

    // SET STANDARD DRIVING AS DEFAULT COMMAND FOR THE DRIVEBASE
    m_drivebase.setDefaultCommand(
        DriveCommands.fieldRelativeDrive(
            m_drivebase,
            () -> driveStickY.value() * invertX,
            () -> driveStickX.value() * invertY,
            () ->
                VisionHelpers.getRotationPower(
                    m_drivebase, turnStickX.value() * invertTheta * 0.5)));

    // m_drivebase.setDefaultCommand(
    //     DriveCommands.fieldRelativeDrive(
    //         m_drivebase,
    //         () -> driveStickY.value() * invertX,
    //         () -> driveStickX.value() * invertY,
    //         () -> turnStickX.value() * invertTheta));

    // Toggle Alliance Strafing
    driverController
        .a()
        .onTrue(
            Commands.runOnce(
                () -> {
                  VisionHelpers.toggleStrafing();
                },
                m_vision));

    driverController.b().onTrue(Commands.runOnce(() -> VisionHelpers.toggleAngleSnapping()));
    // driverController.a().onTrue(Commands.runOnce(() -> m_drivebase.setSpeed(0.4)));

    // ** Example Commands -- Remap, remove, or change as desired **
    // Press B button while driving --> ROBOT-CENTRIC

    // driverController
    //     .b()
    //     .onTrue(
    //         Commands.runOnce(
    //             () ->
    //                 DriveCommands.robotRelativeDrive(
    //                     m_drivebase,
    //                     () -> -driveStickY.value(),
    //                     () -> -driveStickX.value(),
    //                     () -> turnStickX.value()),
    //             m_drivebase));

    // Press X button --> Stop with wheels in X-Lock position
    driverController.x().onTrue(Commands.runOnce(m_drivebase::stopWithX, m_drivebase));

    // Press Y button --> Manually Re-Zero the Gyro
    driverController
        .y()
        .onTrue(
            Commands.runOnce(m_drivebase::zeroHeadingForAlliance, m_drivebase)
                .ignoringDisable(true));

    // Hold right trigger --> Spin up m_intake to setpoint RPM with feed (closed loop)
    driverController
        .rightTrigger()
        .whileTrue(IntakeCommands.runIntakeSpeed(m_intake, 0.5, 0.5))
        // IntakeCommands.setIntakeVelocity(
        //     m_intake, Constants.IntakeConstants.intakeSetpointRPM, 0.8))
        .onFalse(IntakeCommands.stopIntake(m_intake));

    // Hold left trigger --> Spin up m_intake to outtake RPM without feed (closed loop)
    driverController
        .leftTrigger()
        .whileTrue(IntakeCommands.runIntakeSpeed(m_intake, -0.3, -0.5))
        // IntakeCommands.setIntakeVelocity(
        //     m_intake, -Constants.IntakeConstants.intakeSetpointRPM, 0))
        .onFalse(IntakeCommands.stopIntake(m_intake));

    // Hold left bumper --> Retract m_intake
    driverController
        .leftBumper()
        .whileTrue(IntakeCommands.extendIntake(m_intake, -0.20))
        .onFalse(IntakeCommands.stopIntake(m_intake));

    // Hold right bumper --> Extend m_intake
    driverController
        .rightBumper()
        .whileTrue(IntakeCommands.extendIntake(m_intake, 0.30))
        .onFalse(IntakeCommands.stopIntake(m_intake));
    // driverController
    //     .rightBumper()
    //     .whileTrue(
    //         IntakeCommands.setIntakePosition(
    //             m_intake, Constants.IntakeConstants.extendedPositionDegrees));

    // Press 3 lines/start button --> Toggle m_intake oscillation OLD; --> Run torqueCurrentFOC (60
    // A)
    // driverController
    //     .start()
    //     .toggleOnTrue(
    //         IntakeCommands.oscillateIntakePosition(
    //             m_intake, Constants.IntakeConstants.intakeSetpointRPM, 0.5, 0.1, 0.2));
    driverController
        .start()
        .whileTrue(IntakeCommands.setIntakeTorqueCurrent(m_intake, 70, 0.5)); // 70A Stator current

    // POV Up/Down --> Increment/Decrement Drive Speed
    driverController.povUp().onTrue(Commands.runOnce(m_drivebase::increaseSpeed, m_drivebase));
    driverController.povDown().onTrue(Commands.runOnce(m_drivebase::decreaseSpeed, m_drivebase));

    // Press back button --> Stop flywheel (backup/emergency only)
    driverController.back().onTrue(FlywheelCommands.stop(m_flywheel));

    // Press POV LEFT to nudge the robot left
    // driverController
    //     .povLeft()
    //     .whileTrue(
    //         Commands.startEnd(
    //             () -> {
    //               m_drivebase.runVelocity(
    //                   new ChassisSpeeds(Units.inchesToMeters(0.), Units.inchesToMeters(11.0),
    // 0.));
    //             },
    //             // Stop when command ended
    //             m_drivebase::stop,
    //             m_drivebase));

    /*****OPERATOR CONTROLS*****/

    // Press right bumper --> Increment flywheel RPM by 100
    operatorController
        .rightBumper()
        .onTrue(
            Commands.runOnce(
                () ->
                    variableFlywheelRPM =
                        Math.min(variableFlywheelRPM + 100, FLYWHEEL_MAX_RPM - FLYWHEEL_MID_RPM)));
    // .onTrue(Commands.runOnce(() -> m_flywheel.incrementSpeed(true)));

    // Press left bumper --> Decrement flywheel RPM by 100
    operatorController
        .leftBumper()
        .onTrue(
            Commands.runOnce(
                () ->
                    variableFlywheelRPM =
                        Math.max(variableFlywheelRPM - 100, FLYWHEEL_MIN_RPM - FLYWHEEL_MID_RPM)));
    // .onTrue(Commands.runOnce(() -> m_flywheel.incrementSpeed(false)));

    // Hold back button --> Test distance based RPM formula
    operatorController
        .back()
        .whileTrue(
            FlywheelCommands.setVelocity(
                m_flywheel, () -> m_flywheel.getFlywheelRPMFromDistance(10)));

    // Hold right trigger --> Spin up flywheel to setpoint RPM (closed loop)
    operatorController
        .rightTrigger()
        .whileTrue(
            FlywheelCommands.setVelocity(
                m_flywheel, () -> flywheelVelocityRPM.getAsDouble() + variableFlywheelRPM))
        .onFalse(FlywheelCommands.stop(m_flywheel));
    // .whileFalse(FlywheelCommands.setVelocity(m_flywheel, () -> FLYWHEEL_UNCLOG_RPM));

    // Hold left trigger --> Spin up m_intake to setpoint RPM (closed loop)
    operatorController
        .leftTrigger()
        .onTrue(FlywheelCommands.setVelocity(m_flywheel, () -> -1000))
        .onFalse(FlywheelCommands.stop(m_flywheel));

    // Hold POV up --> Run index & uptake
    operatorController
        .povUp()
        .onTrue(FlywheelCommands.runFeed(m_flywheel, 0.80))
        .onTrue(Commands.runOnce(() -> m_intake.runFeed(0.5)))
        .onFalse(FlywheelCommands.stopFeed(m_flywheel))
        .onFalse(Commands.runOnce(() -> m_intake.runFeed(0)));

    // Hold POV down --> Run uptake in reverse
    operatorController
        .povDown()
        .onTrue(FlywheelCommands.runFeed(m_flywheel, -0.35))
        .onFalse(FlywheelCommands.runFeed(m_flywheel, 0));

    if (Constants.getMode() == Mode.SIM) {
      // IN SIMULATION ONLY:
      // Double-press the A button on Joystick3 to run the CameraSweepEvaluator
      // Use WPILib's built-in double-press binding
      joystick3
          .button(1)
          .multiPress(2, 0.2)
          .onTrue(
              Commands.runOnce(
                  () -> {
                    try {
                      sweep.runFullSweep(
                          Filesystem.getOperatingDirectory()
                              .toPath()
                              .resolve("camera_sweep.csv")
                              .toString());
                    } catch (Exception e) {
                      e.printStackTrace();
                    }
                  }));
    }
  }

  /**
   * Use this to pass the MANUAL SHOOT FUEL command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getManualAuto() {
    // NOTE:
    //
    // For teams not using PathPlanner, this auto may be used to simply shoot the pre-loaded fuel
    // into the HUB during AUTO.  Since shooters are beyond the scope of Az-RBSI, you will have to
    // write your own command and call it here.

    // Replace Commands.none() with your command that shoots fuel into the HUB.
    return Commands.none();
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommandPathPlanner() {
    // Use the ``autoChooser`` to define your auto path from the SmartDashboard
    return autoChooserPathPlanner.get();
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public void getAutonomousCommandChoreo() {
    // Put the auto chooser on the dashboard
    SmartDashboard.putData(autoChooserChoreo);

    // Schedule the selected auto during the autonomous period
    RobotModeTriggers.autonomous().whileTrue(autoChooserChoreo.selectedCommandScheduler());
  }

  /** Set the motor neutral mode to BRAKE / COAST for T/F */
  public void setMotorBrake(boolean brake) {
    m_drivebase.setMotorBrake(brake);
  }

  /** Updates the alerts. */
  public void updateAlerts() {
    // AprilTag layout alert
    boolean aprilTagAlertActive = Constants.getAprilTagLayoutType() != AprilTagLayoutType.OFFICIAL;
    aprilTagLayoutAlert.set(aprilTagAlertActive);
    if (aprilTagAlertActive) {
      aprilTagLayoutAlert.setText(
          "Non-official AprilTag layout in use ("
              + Constants.getAprilTagLayoutType().toString()
              + ").");
    }
  }

  /** Drivetrain getter method */
  public Drive getDrivebase() {
    return m_drivebase;
  }

  /**
   * Set up the SysID routines from AdvantageKit
   *
   * <p>NOTE: These are currently only accessible with Constants.AutoType.PATHPLANNER
   */
  private void definesysIdRoutines() {
    if (Constants.getAutoType() == AutoType.PATHPLANNER) {
      // Drivebase characterization
      autoChooserPathPlanner.addOption(
          "Drive Wheel Radius Characterization",
          DriveCommands.wheelRadiusCharacterization(m_drivebase));
      autoChooserPathPlanner.addOption(
          "Drive Simple FF Characterization",
          DriveCommands.feedforwardCharacterization(m_drivebase));

      autoChooserPathPlanner.addOption(
          "Drive SysId (Quasistatic Forward)",
          m_drivebase.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Drive SysId (Quasistatic Reverse)",
          m_drivebase.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
      autoChooserPathPlanner.addOption(
          "Drive SysId (Dynamic Forward)",
          m_drivebase.sysIdDynamic(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Drive SysId (Dynamic Reverse)",
          m_drivebase.sysIdDynamic(SysIdRoutine.Direction.kReverse));

      autoChooserPathPlanner.addOption(
          "Drive SysId (Steer Quasistatic Forward)",
          m_drivebase.sysIdSteerQuasistatic(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Drive SysId (Steer Quasistatic Reverse)",
          m_drivebase.sysIdSteerQuasistatic(SysIdRoutine.Direction.kReverse));
      autoChooserPathPlanner.addOption(
          "Drive SysId (Steer Dynamic Forward)",
          m_drivebase.sysIdSteerDynamic(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Drive SysId (Steer Dynamic Reverse)",
          m_drivebase.sysIdSteerDynamic(SysIdRoutine.Direction.kReverse));

      // Flywheel SysId Characterization
      autoChooserPathPlanner.addOption(
          "Flywheel SysId (Quasistatic Forward)",
          m_flywheel.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Flywheel SysId (Quasistatic Reverse)",
          m_flywheel.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
      autoChooserPathPlanner.addOption(
          "Flywheel SysId (Dynamic Forward)",
          m_flywheel.sysIdDynamic(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Flywheel SysId (Dynamic Reverse)",
          m_flywheel.sysIdDynamic(SysIdRoutine.Direction.kReverse));

      // Intake SysId Characterization
      autoChooserPathPlanner.addOption(
          "Intake SysId (Quasistatic Forward)",
          m_intake.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Intake SysId (Quasistatic Reverse)",
          m_intake.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
      autoChooserPathPlanner.addOption(
          "Intake SysId (Dynamic Forward)", m_intake.sysIdDynamic(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Intake SysId (Dynamic Reverse)", m_intake.sysIdDynamic(SysIdRoutine.Direction.kReverse));
      autoChooserPathPlanner.addOption(
          "Intake Roller SysId (Dynamic Forward)",
          m_intake.sysIdDynamicIntake(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Intake Roller SysId (Dynamic Reverse)",
          m_intake.sysIdDynamicIntake(SysIdRoutine.Direction.kReverse));
      autoChooserPathPlanner.addOption(
          "Intake Roller SysId (Quasistatic Forward)",
          m_intake.sysIdQuasistaticIntake(SysIdRoutine.Direction.kForward));
      autoChooserPathPlanner.addOption(
          "Intake Roller SysId (Quasistatic Reverse)",
          m_intake.sysIdQuasistaticIntake(SysIdRoutine.Direction.kReverse));
    }
  }

  public void stopAll() {
    m_intake.stopIntake();
    m_intake.stopPosition();
    m_flywheel.stop();
  }

  /**
   * Example Choreo auto command
   *
   * <p>NOTE: This would normally be in a separate file.
   */
  private AutoRoutine twoPieceAuto() {
    AutoRoutine routine = autoFactoryChoreo.newRoutine("twoPieceAuto");

    // Load the routine's trajectories
    AutoTrajectory pickupTraj = routine.trajectory("pickupGamepiece");
    AutoTrajectory scoreTraj = routine.trajectory("scoreGamepiece");

    // When the routine begins, reset odometry and start the first trajectory
    routine.active().onTrue(Commands.sequence(pickupTraj.resetOdometry(), pickupTraj.cmd()));

    // Starting at the event marker named "m_intake", run the m_intake
    // pickupTraj.atTime("m_intake").onTrue(intakeSubsystem.m_intake());

    // When the trajectory is done, start the next trajectory
    pickupTraj.done().onTrue(scoreTraj.cmd());

    // While the trajectory is active, prepare the scoring subsystem
    // scoreTraj.active().whileTrue(scoringSubsystem.getReady());

    // When the trajectory is done, score
    // scoreTraj.done().onTrue(scoringSubsystem.score());

    return routine;
  }

  public void recordTotalSubsystemCurrentDraw() {
    double totalCurrentDraw =
        m_drivebase.getTotalCurrent() + m_flywheel.getTotalCurrent() + m_intake.getTotalCurrent();
    Logger.recordOutput("Total Subsystem Current", totalCurrentDraw);
  }
}
