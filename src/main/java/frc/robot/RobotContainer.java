// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.Constants.*;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.*;
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.ControlScheme;
import frc.robot.Constants.ControllerConstants;
import frc.robot.commands.*;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOTalonFXReal;
import frc.robot.subsystems.drive.ModuleIOTalonFXSim;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.gripper.Gripper;
import frc.robot.subsystems.gripper.GripperConstants;
import frc.robot.subsystems.objectivetracker.ObjectiveTracker;
import frc.robot.subsystems.trader.Trader;
import frc.robot.subsystems.vision.*;
import frc.robot.util.AutoAlign;
import frc.robot.util.BetterAutoChooser;
import frc.robot.util.RobotUtil;
import frc.robot.util.io.GuitarHeroController;
import frc.robot.util.sim.Arena2026Bunnybots;
import frc.robot.util.sim.HarvestHavocCarrotOnFly;
import frc.robot.util.sim.SimulationManager;
import java.io.File;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.UnaryOperator;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // subsystems
  private final Drive drive;
  private final Vision vision;
  private final Elevator elevator;
  private final Arm arm;
  private final Gripper gripper;
  private final Trader trader;

  // controllers
  private ControlScheme controlScheme = ControlScheme.MAIN;
  private final CommandXboxController driverController =
      new CommandXboxController(ControllerConstants.DRIVER_CONTROLLER_PORT);
  private final CommandXboxController operatorController =
      new CommandXboxController(ControllerConstants.OPERATOR_CONTROLLER_PORT);
  private GuitarHeroController guitarHeroController;

  // dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  // full auto stuff
  private final LoggedNetworkBoolean isTeleopFullAuto;
  private final Command fullAuto;

  // Simulated things
  private final SwerveDriveSimulation driveSimulation;
  private final SimulationManager sim;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (currentMode) {
      case REAL -> {
        driveSimulation = null;
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFXReal(TunerConstants.FrontLeft),
                new ModuleIOTalonFXReal(TunerConstants.FrontRight),
                new ModuleIOTalonFXReal(TunerConstants.BackLeft),
                new ModuleIOTalonFXReal(TunerConstants.BackRight),
                pose -> {});
        elevator = new Elevator();
        arm = new Arm(elevator::getPositionMeters);
        gripper = new Gripper();
        trader = new Trader();
        vision =
            new Vision(
                drive,
                new VisionIO[] {
                  new VisionIOPhotonVision(
                      VisionConstants.CAMERA_0_NAME, VisionConstants.CAMERA_0_OFFSET),
                  new VisionIOPhotonVision(
                      VisionConstants.CAMERA_1_NAME, VisionConstants.CAMERA_1_OFFSET),
                  new VisionIOPhotonVision(
                      VisionConstants.CAMERA_2_NAME, VisionConstants.CAMERA_2_OFFSET),
                  new VisionIOPhotonVision(
                      VisionConstants.CAMERA_3_NAME, VisionConstants.CAMERA_3_OFFSET)
                },
                new ObjectIO[] {
                  new ObjectIOPhotonVision(
                      VisionConstants.OD_CAMERA_0_NAME,
                      () ->
                          VisionConstants.OD_CAMERA_0_BASE_OFFSET.plus(
                              new Transform3d(
                                  0,
                                  0,
                                  // manually calculate stage 1 height so we don't have to divide
                                  // given carriage height by two every cycle
                                  elevator.getPositionRad() * ElevatorConstants.DRUM_RADIUS,
                                  Rotation3d.kZero)))
                });
        sim = null;
      }
      case SIM -> {
        Arena2026Bunnybots arena = new Arena2026Bunnybots();
        SimulatedArena.overrideInstance(arena);
        driveSimulation =
            new SwerveDriveSimulation(
                Drive.getMapleSimConfig(), new Pose2d(3, 3, new Rotation2d()));
        SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
        drive =
            new Drive(
                new GyroIOSim(driveSimulation.getGyroSimulation()) {},
                new ModuleIOTalonFXSim(TunerConstants.FrontLeft, driveSimulation.getModules()[0]),
                new ModuleIOTalonFXSim(TunerConstants.FrontRight, driveSimulation.getModules()[1]),
                new ModuleIOTalonFXSim(TunerConstants.BackLeft, driveSimulation.getModules()[2]),
                new ModuleIOTalonFXSim(TunerConstants.BackRight, driveSimulation.getModules()[3]),
                driveSimulation::setSimulationWorldPose);
        vision =
            new Vision(
                drive,
                new VisionIOPhotonVisionSim(
                    VisionConstants.CAMERA_0_NAME,
                    VisionConstants.CAMERA_0_OFFSET,
                    driveSimulation::getSimulatedDriveTrainPose),
                new VisionIOPhotonVisionSim(
                    VisionConstants.CAMERA_1_NAME,
                    VisionConstants.CAMERA_1_OFFSET,
                    driveSimulation::getSimulatedDriveTrainPose),
                new VisionIOPhotonVisionSim(
                    VisionConstants.CAMERA_2_NAME,
                    VisionConstants.CAMERA_2_OFFSET,
                    driveSimulation::getSimulatedDriveTrainPose),
                new VisionIOPhotonVisionSim(
                    VisionConstants.CAMERA_3_NAME,
                    VisionConstants.CAMERA_3_OFFSET,
                    driveSimulation::getSimulatedDriveTrainPose));
        elevator = new Elevator();
        arm = new Arm(elevator::getPositionMeters);
        gripper = new Gripper();
        trader = new Trader();
        sim =
            SimulationManager.createInstance(
                elevator, trader, gripper, driveSimulation, drive::getChassisSpeeds);
      }
      default -> {
        /* REPLAY */
        driveSimulation = null;
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                pose -> {});
        vision =
            new Vision(
                drive, new VisionIO() {}, new VisionIO() {}, new VisionIO() {}, new VisionIO() {});
        elevator = new Elevator();
        arm = new Arm(elevator::getPositionMeters);
        gripper = new Gripper();
        trader = new Trader();
        sim = null;
      }
    }

    // Configure the trigger bindings
    configureBindings();

    LoggedDashboardChooser<ControlScheme> controlProfiles =
        new LoggedDashboardChooser<>("Control Profile");
    controlProfiles.addOption("Main", ControlScheme.MAIN);
    controlProfiles.addDefaultOption("Guitar Hero Operator", ControlScheme.GUITAR_HERO);
    controlProfiles.addOption("Testing", ControlScheme.TEST);
    controlProfiles.onChange(this::setControlScheme);

    // Set up commands for PathPlanner & BLine
    configureAutoCommands();

    // Set up BLine paths
    addBLinePaths();

    // Set up full autos
    SelfDriving selfDriving =
        new SelfDriving(
            ObjectiveTracker.initialize(drive, vision, elevator, gripper, trader),
            drive,
            elevator,
            arm,
            gripper,
            trader);
    LoggedDashboardChooser<File> strategyChooser =
        new LoggedDashboardChooser<>("Full Auto Strategy");
    selfDriving.setUpChooser(strategyChooser);
    fullAuto = selfDriving.routine();
    isTeleopFullAuto = new LoggedNetworkBoolean("/SmartDashboard/SelfDriving/StartTeleop", false);

    // Have the autoChooser pull in all PathPlanner autos as options
    autoChooser =
        new LoggedDashboardChooser<>("Auto Chooser", BetterAutoChooser.buildAutoChooser());
    autoChooser.addOption("Full Self Driving", selfDriving.routine());
    autoChooser.addOption(
        "System Check (Full)", Autos.fullSystemCheck(drive, elevator, arm, gripper, trader));
    autoChooser.addOption(
        "System Check (Superstructure)", Autos.superstructureCheck(elevator, arm, gripper, trader));

    // Set up SysId routines when not in competition
    if (!DriverStation.isFMSAttached()) {
      autoChooser.addOption(
          "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
      autoChooser.addOption(
          "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
      autoChooser.addOption(
          "Drive SysId (Quasistatic Forward)",
          drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
      autoChooser.addOption(
          "Drive SysId (Quasistatic Reverse)",
          drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
      autoChooser.addOption(
          "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
      autoChooser.addOption(
          "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
    }

    // Visualize BLine Paths
    //    autoChooser.onChange(
    //        command -> {
    //          Path path = BLineAutoBuilder.getPathFromCommand(command);
    //          BLineField.drawPath(drive.field, "path", path != null ? path : new Path());
    //        });

    DriverStation.silenceJoystickConnectionWarning(true);

    SmartDashboard.putData(CommandScheduler.getInstance());
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    RobotUtil.setDriverController(driverController);
    RobotUtil.setOperatorController(operatorController);

    /* Drive commands */
    // Default command, normal field-relative drive
    Command defaultDriveCommand =
        DriveCommands.joystickDrive(
                drive,
                () -> -driverController.getLeftY(),
                () -> -driverController.getLeftX(),
                () -> -driverController.getRightX())
            .withName("Default Drive");
    // Lock wheels to X pattern
    Command lockWheels = Commands.startEnd(drive::stopWithX, () -> {}, drive);
    // Reset gyro to 0°
    Command zeroGyro = Commands.runOnce(() -> drive.zeroGyro(true), drive).ignoringDisable(true);
    Command autoAlign =
        DriveCommands.alignToTarget(drive, AutoAlign::getLastAPTarget).withName("Auto Align");
    // Auto align to pantry (locked angle and y)
    Command pantryAlign =
        Commands.runOnce(
                () ->
                    AutoAlign.setTargetPose(
                        AutoAlign.Target.PANTRY,
                        ObjectiveTracker.getInstance().findPantryAlignPose(drive.getPose())))
            .andThen(DriveCommands.alignToTarget(drive, AutoAlign::getLastAPTarget))
            .andThen(
                DriveCommands.singleAxisJoystickDrive(
                        drive,
                        () -> -driverController.getLeftY(),
                        () -> AutoAlign.getLastTargetPose().getY(),
                        // avoid recomputing nearest pantry
                        () -> AutoAlign.getLastTargetPose().getRotation())
                    .beforeStarting(() -> drive.setSpeedLimiter(true))
                    .finallyDo(() -> drive.setSpeedLimiter(false)))
            .withName("Pantry Align");
    // Set auto align targets
    Command ovenAlign =
        Commands.runOnce(() -> AutoAlign.setTarget(AutoAlign.Target.OVEN, drive.getPose()));
    Command rampAlign =
        Commands.runOnce(() -> AutoAlign.setTarget(AutoAlign.Target.RAMP, drive.getPose()));
    Command depotAlign =
        Commands.runOnce(() -> AutoAlign.setTarget(AutoAlign.Target.DEPOT, drive.getPose()));
    Command tableAlign =
        Commands.runOnce(() -> AutoAlign.setTarget(AutoAlign.Target.TABLE, drive.getPose()));
    // manual speed limiting
    Command speedLimit =
        Commands.startEnd(() -> drive.setSpeedLimiter(true), () -> drive.setSpeedLimiter(false));

    /* Elevator commands */
    DoubleSupplier elevatorJoystick =
        () ->
            Math.copySign(
                Math.pow(
                    MathUtil.applyDeadband(
                        operatorController.getLeftY(), ControllerConstants.OPERATOR_DEADBAND),
                    2),
                -operatorController.getLeftY());
    Command manualElevator = elevator.manualControl(elevatorJoystick).withName("Manual Elevator");
    Command elevatorHoming = elevator.homingSequence().withName("Elevator Homing");
    Command rampElevator = elevator.ramp().withName("Ramp Elevator");
    Command l1Elevator = elevator.l1().withName("L1 Elevator");
    Command l2Elevator = elevator.l2().withName("L2 Elevator");
    Command l3Elevator = elevator.l3().withName("L3 Elevator");
    // emergency disable while true
    Command disableElevator = elevator.release().withName("Disable Elevator");

    /* End effector commands */
    Command groundIntake =
        Superstructure.intakeFromGround(elevator, arm, gripper).withName("Ground Intake");
    Command gripperIntake = Superstructure.intake(arm, gripper).withName("Gripper Intake");
    Command gripperEject = Superstructure.outtake(arm, gripper).withName("Gripper Eject");
    Command deployTongue = arm.tongue().withName("Tongue Deploy");
    Command deepTongue = arm.deepTongue().withName("Deep Tongue Deploy");

    /* Trader commands */
    Command traderEject = trader.eject().withName("Trader Eject");
    Command traderReverse = trader.reverse().withName("Trader Reverse");

    drive.setDefaultCommand(defaultDriveCommand);
    gripper.setDefaultCommand(gripper.hold(arm).withName("Gripper Default Hold"));

    // elevator override
    new Trigger(() -> elevatorJoystick.getAsDouble() != 0.0).whileTrue(manualElevator);

    /* driver controls */
    driverController.x().whileTrue(lockWheels);
    driverController.y().onTrue(zeroGyro);
    driverController.a().onTrue(tableAlign).whileTrue(autoAlign);
    BooleanSupplier isPossessing = () -> gripper.isLoaded() || trader.isLoaded();
    Command ovenOrRampAlign = new ConditionalCommand(ovenAlign, rampAlign, isPossessing);
    driverController.leftBumper().onTrue(ovenOrRampAlign).whileTrue(autoAlign);
    driverController.rightBumper().and(isPossessing).whileTrue(pantryAlign);
    driverController
        .rightBumper()
        .and(() -> !isPossessing.getAsBoolean())
        .onTrue(depotAlign)
        .whileTrue(autoAlign);
    driverController.b().whileTrue(speedLimit);

    /* operator controls */
    RobotUtil.RumbleRequest elevatorRumble = new RobotUtil.RumbleRequest(0.8, 0);
    Command rumbleCommand =
        Commands.startEnd(
            () -> RobotUtil.requestOperatorRumble(elevatorRumble),
            () -> RobotUtil.stopOperatorRumble(elevatorRumble));
    // controller vibrates when elevator buttons are pressed
    operatorController.rightBumper().whileTrue(groundIntake).whileTrue(rumbleCommand);
    operatorController.povDown().onTrue(rampElevator).whileTrue(rumbleCommand);
    operatorController.povLeft().onTrue(l1Elevator).whileTrue(rumbleCommand);
    operatorController.povRight().onTrue(l2Elevator).whileTrue(rumbleCommand);
    operatorController.povUp().onTrue(l3Elevator).whileTrue(rumbleCommand);
    operatorController.leftBumper().onTrue(elevatorHoming).whileTrue(rumbleCommand);
    operatorController.start().whileTrue(disableElevator); // menu

    operatorController.b().whileTrue(gripperIntake);
    operatorController.y().whileTrue(gripperEject);
    operatorController.leftTrigger().whileTrue(deployTongue);
    operatorController.rightTrigger().whileTrue(deepTongue);

    operatorController.a().whileTrue(traderEject);
    operatorController.x().whileTrue(traderReverse);
    // test mode (single controller)
    BooleanSupplier testProfile = () -> controlScheme == ControlScheme.TEST;
    /* todo implementation */

    /* keyboard controls for sim */
    if (currentMode == Constants.Mode.SIM) {
      CommandGenericHID keyboard = new CommandGenericHID(3);

      // superstructure keybinds
      keyboard.button(1).onTrue(l1Elevator);
      keyboard.button(2).onTrue(l2Elevator);
      keyboard.button(3).onTrue(l3Elevator);
      keyboard.button(4).onTrue(rampElevator);
      keyboard.button(5).whileTrue(groundIntake);
      keyboard.button(6).whileTrue(gripperIntake);
      keyboard.button(7).whileTrue(gripperEject);
      keyboard.button(8).whileTrue(traderEject);

      keyboard.button(12).onTrue(ovenOrRampAlign).whileTrue(autoAlign);
      keyboard.button(13).and(isPossessing).whileTrue(pantryAlign);
      keyboard
          .button(13)
          .and(new Trigger(isPossessing).negate())
          .onTrue(depotAlign)
          .whileTrue(autoAlign);

      // drop carrots
      keyboard
          .button(9)
          .onTrue(
              Commands.runOnce(
                  () ->
                      sim.dropCarrot(
                          RobotUtil.isRedAlliance()
                              ? HarvestHavocCarrotOnFly.CarrotStations.RED_RAMP
                              : HarvestHavocCarrotOnFly.CarrotStations.BLUE_RAMP)));
      keyboard
          .button(10)
          .onTrue(
              Commands.runOnce(
                  () ->
                      sim.dropCarrot(
                          RobotUtil.isRedAlliance()
                              ? HarvestHavocCarrotOnFly.CarrotStations.RED_REAR_DEPOT
                              : HarvestHavocCarrotOnFly.CarrotStations.BLUE_REAR_DEPOT)));
      keyboard
          .button(11)
          .onTrue(
              Commands.runOnce(
                  () ->
                      sim.dropCarrot(
                          RobotUtil.isRedAlliance()
                              ? HarvestHavocCarrotOnFly.CarrotStations.RED_SIDE_DEPOT
                              : HarvestHavocCarrotOnFly.CarrotStations.BLUE_SIDE_DEPOT)));
    }
  }

  private void configureAutoCommands() {
    Command pantryAlign =
        Commands.runOnce(() -> AutoAlign.setTarget(AutoAlign.Target.PANTRY, drive.getPose()))
            .andThen(DriveCommands.alignToTarget(drive, AutoAlign::getLastAPTarget));
    Command ovenAlign =
        Commands.runOnce(() -> AutoAlign.setTarget(AutoAlign.Target.OVEN, drive.getPose()))
            .andThen(DriveCommands.alignToTarget(drive, AutoAlign::getLastAPTarget));
    Command rampAlign =
        Commands.runOnce(() -> AutoAlign.setTarget(AutoAlign.Target.RAMP, drive.getPose()))
            .andThen(DriveCommands.alignToTarget(drive, AutoAlign::getLastAPTarget));

    Command scorePantry =
        pantryAlign.andThen(
            Superstructure.outtake(arm, gripper).withTimeout(GripperConstants.OUTTAKE_TIMEOUT));
    Command scoreOven =
        Commands.sequence(ovenAlign, trader.eject().until(() -> !trader.isLoaded()));
    Command intakeFromRamp =
        Commands.sequence(rampAlign, Superstructure.intake(arm, gripper).until(gripper::isLoaded));
    Command intakeFromGround =
        Superstructure.intakeFromGround(elevator, arm, gripper)
            .until(gripper::isLoaded)
            .withTimeout(GripperConstants.AUTO_INTAKE_TIMEOUT);
    if (Constants.currentMode == Constants.Mode.SIM) {
      intakeFromRamp =
          intakeFromRamp.alongWith(
              Commands.runOnce(
                  () ->
                      SimulationManager.getInstance()
                          .dropCarrot(
                              RobotUtil.isRedAlliance()
                                  ? HarvestHavocCarrotOnFly.CarrotStations.RED_RAMP
                                  : HarvestHavocCarrotOnFly.CarrotStations.BLUE_RAMP)));
    }

    NamedCommands.registerCommand("ScorePantry", scorePantry);
    NamedCommands.registerCommand("ScoreL1", Autos.scorePantry(0, drive, elevator, arm, gripper));
    NamedCommands.registerCommand("ScoreL2", Autos.scorePantry(1, drive, elevator, arm, gripper));
    NamedCommands.registerCommand("ScoreL3", Autos.scorePantry(2, drive, elevator, arm, gripper));
    NamedCommands.registerCommand("ScoreOven", scoreOven);
    NamedCommands.registerCommand("IntakeRamp", intakeFromRamp);
    NamedCommands.registerCommand("IntakeGround", intakeFromGround);

    NamedCommands.registerCommand("ElevatorStow", elevator.stow());
    NamedCommands.registerCommand("ElevatorRamp", elevator.ramp());
    NamedCommands.registerCommand("ElevatorL1", elevator.l1());
    NamedCommands.registerCommand("ElevatorL2", elevator.l2());
    NamedCommands.registerCommand("ElevatorL3", elevator.l3());
  }

  private void addBLinePaths() {
    BLineAutos.configure(drive);

    NamedCommands.registerCommands(BLineAutos.getAllPathCommands());
  }

  public void setControlScheme(ControlScheme newScheme) {
    if (newScheme == ControlScheme.GUITAR_HERO) {
      configureGuitarHeroController();
    }
    controlScheme = newScheme;
  }

  private void configureGuitarHeroController() {
    if (guitarHeroController == null) {
      // lazy instantiation
      guitarHeroController =
          new GuitarHeroController(ControllerConstants.GUITAR_HERO_CONTROLLER_PORT);

      // configure triggers only once
      /* Elevator commands */
      Command manualElevatorUp =
          elevator
              .manualControl(() -> ElevatorConstants.MANUAL_SPEED_MAGNITUDE_UP)
              .withName("Manual Elevator");
      Command manualElevatorDown =
          elevator
              .manualControl(() -> ElevatorConstants.MANUAL_SPEED_MAGNITUDE_DOWN)
              .withName("Manual Elevator");
      Command elevatorHoming = elevator.homingSequence().withName("Elevator Homing");
      Command rampElevator = elevator.ramp().withName("Ramp Elevator");
      Command l1Elevator = elevator.l1().withName("L1 Elevator");
      Command l2Elevator = elevator.l2().withName("L2 Elevator");
      Command l3Elevator = elevator.l3().withName("L3 Elevator");
      Command disableElevator = elevator.release().withName("Disable Elevator");

      /* End effector commands */
      Command groundIntake =
          Superstructure.intakeFromGround(elevator, arm, gripper).withName("Ground Intake");
      Command gripperIntake = Superstructure.intake(arm, gripper).withName("Gripper Intake");
      Command gripperEject = Superstructure.outtake(arm, gripper).withName("Gripper Eject");
      Command deployTongue = arm.tongue().withName("Tongue Deploy");
      Command deepTongue = arm.deepTongue().withName("Deep Tongue Deploy");
      Command disableArm = arm.release().withName("Arm Disable");

      /* Trader commands */
      Command traderReverse = trader.reverse().withName("Trader Reverse");
      Command traderEject = trader.eject().withName("Trader Eject");

      // controls are only active during the correct mode
      BooleanSupplier guitarHeroControls = () -> controlScheme == ControlScheme.GUITAR_HERO;
      // devious strum bar combinations
      BooleanSupplier upStrumBar = guitarHeroController.povUp();
      BooleanSupplier downStrumBar = guitarHeroController.povDown();
      BooleanSupplier neutralStrumBar = guitarHeroController.povCenter();

      // main elevator controls
      // since neutral strum is the default state, don't let it fire an onTrue command when the
      // operator lets go of the strum bar without repressing the fret
      UnaryOperator<Command> neutralOnly =
          command ->
              // this is jank but needed to prevent accidental subsystem requirements
              Commands.deferredProxy(
                  () -> neutralStrumBar.getAsBoolean() ? command : Commands.none());
      guitarHeroController
          .green()
          .and(guitarHeroControls)
          .whileTrue(neutralOnly.apply(groundIntake));
      guitarHeroController.red().and(guitarHeroControls).onTrue(neutralOnly.apply(rampElevator));
      guitarHeroController.yellow().and(guitarHeroControls).onTrue(neutralOnly.apply(l1Elevator));
      guitarHeroController.blue().and(guitarHeroControls).onTrue(neutralOnly.apply(l2Elevator));
      guitarHeroController.orange().and(guitarHeroControls).onTrue(neutralOnly.apply(l3Elevator));
      // elevator backup controls
      guitarHeroController
          .green()
          .and(guitarHeroControls)
          .and(upStrumBar)
          .whileTrue(manualElevatorUp);
      guitarHeroController
          .red()
          .and(guitarHeroControls)
          .and(upStrumBar)
          .whileTrue(manualElevatorDown);
      guitarHeroController.blue().and(guitarHeroControls).and(upStrumBar).onTrue(elevatorHoming);
      guitarHeroController
          .orange()
          .and(guitarHeroControls)
          .and(upStrumBar)
          .whileTrue(disableElevator);
      // other subsystem controls
      guitarHeroController
          .green()
          .and(guitarHeroControls)
          .and(downStrumBar)
          .whileTrue(gripperIntake);
      guitarHeroController.red().and(guitarHeroControls).and(downStrumBar).whileTrue(gripperEject);
      guitarHeroController
          .yellow()
          .and(guitarHeroControls)
          .and(downStrumBar)
          .and(guitarHeroController.whammyBar().negate())
          .whileTrue(deployTongue);
      guitarHeroController
          .yellow()
          .and(guitarHeroControls)
          .and(downStrumBar)
          .and(guitarHeroController.whammyBar())
          .whileTrue(deepTongue);
      guitarHeroController
          .blue()
          .and(guitarHeroControls)
          .and(downStrumBar)
          .whileTrue(traderReverse);
      guitarHeroController
          .orange()
          .and(guitarHeroControls)
          .and(downStrumBar)
          .whileTrue(traderEject);
      guitarHeroController.yellow().and(guitarHeroControls).and(upStrumBar).whileTrue(disableArm);
    }
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  public boolean isTeleopFullAuto() {
    return isTeleopFullAuto.get();
  }

  public Command getFullAutoCommand() {
    return fullAuto;
  }

  public void resetSimulationField() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    ObjectiveTracker.getInstance().reset();

    driveSimulation.setSimulationWorldPose(new Pose2d(3, 3, new Rotation2d()));
    SimulatedArena.getInstance().resetFieldForAuto();
    sim.preloadTrader();
  }

  public void simulationInit() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    if (!DriverStation.isAutonomous()) {
      sim.undoTraderPreload();
    }
  }

  public void updateSimulation() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    sim.simulationPeriodic();
  }
}
