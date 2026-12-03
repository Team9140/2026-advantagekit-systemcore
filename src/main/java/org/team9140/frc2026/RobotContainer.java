// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.team9140.frc2026;

import static org.wpilib.units.Units.Seconds;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.commands.AutonomousRoutines;
import org.team9140.frc2026.generated.TunerConstants;
import org.team9140.frc2026.subsystems.drive.CommandSwerveDrivetrain;
import org.team9140.frc2026.subsystems.drive.SwerveDriveIO;
import org.team9140.frc2026.subsystems.extender.Extender;
import org.team9140.frc2026.subsystems.extender.ExtenderIO;
import org.team9140.frc2026.subsystems.extender.ExtenderIOReal;
import org.team9140.frc2026.subsystems.extender.ExtenderIOSim;
import org.team9140.frc2026.subsystems.feeder.Feeder;
import org.team9140.frc2026.subsystems.feeder.FeederIO;
import org.team9140.frc2026.subsystems.feeder.FeederIOReal;
import org.team9140.frc2026.subsystems.hood.Hood;
import org.team9140.frc2026.subsystems.hood.HoodIO;
import org.team9140.frc2026.subsystems.hood.HoodIOReal;
import org.team9140.frc2026.subsystems.hood.HoodIOSim;
import org.team9140.frc2026.subsystems.roller.Roller;
import org.team9140.frc2026.subsystems.roller.RollerIO;
import org.team9140.frc2026.subsystems.roller.RollerIOReal;
import org.team9140.frc2026.subsystems.shooter.Shooter;
import org.team9140.frc2026.subsystems.shooter.ShooterIO;
import org.team9140.frc2026.subsystems.shooter.ShooterIOReal;
import org.team9140.frc2026.subsystems.shooter.ShooterIOSim;
import org.team9140.frc2026.subsystems.spinner.Spinner;
import org.team9140.frc2026.subsystems.spinner.SpinnerIO;
import org.team9140.frc2026.subsystems.spinner.SpinnerIOReal;
import org.team9140.frc2026.subsystems.turret.Turret;
import org.team9140.frc2026.subsystems.turret.TurretIO;
import org.team9140.frc2026.subsystems.turret.TurretIOReal;
import org.team9140.frc2026.subsystems.turret.TurretIOSim;
import org.team9140.frc2026.subsystems.vision.Vision;
import org.team9140.frc2026.subsystems.vision.VisionConstants;
import org.team9140.frc2026.subsystems.vision.VisionIO;
import org.team9140.frc2026.subsystems.vision.VisionIOLimelight;
import org.team9140.frc2026.subsystems.vision.VisionIOPhotonVisionSim;

import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.TunableInt;
import org.wpilib.tunable.Tunables;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
@SuppressWarnings("unused")
public class RobotContainer {
  private final Roller roller;
  private final Extender extender;
  private final Turret turret;
  private final Hood hood;
  private final Shooter shooter;
  private final Spinner spinner;
  private final Feeder feeder;
  private final Vision vision;
  private final CommandSwerveDrivetrain drivetrain;
  private final AutonomousRoutines autos;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL -> {
        drivetrain = new CommandSwerveDrivetrain(TunerConstants.createRealDrivetrain());
        vision = new Vision(drivetrain::addVisionMeasurement,
            new VisionIOLimelight(VisionConstants.camera0Name, drivetrain::getRotation),
            new VisionIOLimelight(VisionConstants.camera1Name, drivetrain::getRotation),
            new VisionIOLimelight(VisionConstants.camera2Name, drivetrain::getRotation));
        roller = new Roller(new RollerIOReal());
        extender = new Extender(new ExtenderIOReal());
        turret = new Turret(new TurretIOReal());
        hood = new Hood(new HoodIOReal());
        shooter = new Shooter(new ShooterIOReal());
        spinner = new Spinner(new SpinnerIOReal());
        feeder = new Feeder(new FeederIOReal());
      }
      case SIM -> {
        drivetrain = new CommandSwerveDrivetrain(TunerConstants.createSimDrivetrain());
        vision = new Vision(
            drivetrain::addVisionMeasurement,
            new VisionIOPhotonVisionSim(VisionConstants.camera0Name, VisionConstants.robotToCamera0,
                drivetrain::getDrivetrainPose),
            new VisionIOPhotonVisionSim(VisionConstants.camera1Name, VisionConstants.robotToCamera1,
                drivetrain::getDrivetrainPose),
            new VisionIOPhotonVisionSim(VisionConstants.camera2Name, VisionConstants.robotToCamera2,
                drivetrain::getDrivetrainPose));
        roller = new Roller(new RollerIOReal());
        extender = new Extender(new ExtenderIOSim());
        turret = new Turret(new TurretIOSim());
        hood = new Hood(new HoodIOSim());
        shooter = new Shooter(new ShooterIOSim());
        spinner = new Spinner(new SpinnerIOReal());
        feeder = new Feeder(new FeederIOReal());
      }
      default -> { // This is replay but we need a default case for it to work
        drivetrain = new CommandSwerveDrivetrain(new SwerveDriveIO() {
        });
        vision = new Vision(drivetrain::addVisionMeasurement, new VisionIO[]{new VisionIO(){}, new VisionIO(){}, new VisionIO(){}});
        roller = new Roller(new RollerIO() {
        });
        extender = new Extender(new ExtenderIO() {
        });
        turret = new Turret(new TurretIO() {
        });
        hood = new Hood(new HoodIO() {
        });
        shooter = new Shooter(new ShooterIO() {
        });
        spinner = new Spinner(new SpinnerIO() {
        });
        feeder = new Feeder(new FeederIO() {
        });
      }
    }

    // Set up subsystems
    turret.setRobotDataSuppliers(drivetrain::getDrivetrainPose, drivetrain::getDrivetrainSpeeds);
    shooter.setRobotDataSuppliers(drivetrain::getDrivetrainPose, drivetrain::getDrivetrainSpeeds);
    hood.setRobotDataSuppliers(drivetrain::getDrivetrainPose, drivetrain::getDrivetrainSpeeds);
    autos = new AutonomousRoutines(drivetrain, turret, shooter, hood, feeder, spinner, extender, roller);
    configureBindings(); // Configure the trigger bindings
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be
   * created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with
   * an arbitrary
   * predicate, or via the named factories in {@link
   * org.wpilib.command2.button.CommandGenericHID}'s subclasses for
   * {@link
   * CommandXboxController
   * Xbox}/{@link org.wpilib.command2.button.CommandPS4Controller
   * PS4} controllers or
   * {@link org.wpilib.command2.button.CommandJoystick Flight
   * joysticks}.
   */

  private final CommandXboxController controller = new CommandXboxController(0);

  @AutoLogOutput
  private Trigger readyToShoot;

  private void configureBindings() {
    Command normalDriveCommand = drivetrain.teleopDrive(controller::getLeftX, controller::getLeftY,
        controller::getRightX);
    drivetrain.setDefaultCommand(normalDriveCommand);

    readyToShoot = hood.atPosition.and(shooter.atVelocity).and(turret.atPosition);

    Trigger wantAim = this.controller.rightTrigger(0.3).debounce(
        Seconds.of(Constants.Turret.TURN_SHOOTER_OFF_TIME),
        DebounceType.FALLING);
    Trigger wantShoot = this.controller.rightTrigger(0.9);

    Command aimOnCommand = turret.aim().alongWith(shooter.aim()).alongWith(hood.aim()).named("aim on");
    Command aimOffCommand = turret.off().alongWith(shooter.off()).alongWith(hood.off()).named("aim off");
    wantAim.onTrue(aimOnCommand).onFalse(aimOffCommand);
    wantAim.whileTrue(drivetrain.shootingDrive(controller::getLeftX, controller::getLeftY, controller::getRightX));

    Command shootOnCommand = spinner.feed().alongWith(feeder.feed()).named("shoot on");
    Command shootOffCommand = spinner.off().alongWith(feeder.reverseAndOff()).named("shoof off");
    wantShoot.and(readyToShoot).onTrue(shootOnCommand).onFalse(shootOffCommand);

    Trigger wantIntake = this.controller.rightBumper();

    wantShoot.and(wantIntake)
        .onTrue(extender.armOut().andThen(roller.intake()).named("intake"));

    wantShoot.and(wantIntake.negate())
        .onTrue(roller.intake().andThen(extender.jiggle()).named("intake jiggle"));

    wantShoot.negate().and(wantIntake)
        .onTrue(extender.armOut().andThen(roller.intake()).named("intake"));

    wantShoot.negate().and(wantIntake.negate())
        .onTrue(extender.armOut().andThen(roller.off()).named("intake out and off"));

    controller.leftBumper().onTrue(extender.armIn());

    // I don't think there's replacement for entering numbers yet so still using
    // smart dashboard
    TunableInt tuningRPM = Tunables.addInt("tuning RPM", 2500);
    TunableDouble tuningAngle = Tunables.addDouble("tuning angle", 24.0);
    Command tuningCommand = turret.off()
        .alongWith(shooter.tuning(() -> tuningRPM.get()))
        .alongWith(hood.tuning(() -> tuningAngle.get())).named("whole shooter to tuning values");
    this.controller.y().onTrue(tuningCommand).onFalse(aimOffCommand);
    this.controller.x().onTrue(shootOnCommand).onFalse(shootOffCommand);
  }

  public void runSubsystemPeriodics() {
    drivetrain.periodic();
    vision.periodic();
    shooter.periodic();
    turret.periodic();
    hood.periodic();
    extender.periodic();
    roller.periodic();
    feeder.periodic();
    spinner.periodic();
  }

  /**
   * Used to put the poses needed for 3d visualization in advantagescope.
   * It should only be called during simulation.
   * 
   */
  public void updateViz() {
    Pose3d intakePose = new Pose3d(
        extender.getPosition() * Math.cos(Units.degreesToRadians(-6.689)),
        0,
        extender.getPosition() * Math.sin(Units.degreesToRadians(-6.689)),
        new Rotation3d());

    Pose3d turretPose = new Pose3d(Constants.Turret.POSITION_TO_ROBOT.getX(), Constants.Turret.POSITION_TO_ROBOT.getY(),
        0.345,
        new Rotation3d(0, 0, Units.rotationsToRadians(turret.getPosition())));

    Pose3d hoodPose = turretPose.transformBy(new Transform3d(Constants.Turret.TURRET_AXIS_TO_FLYWHEEL_AXIS,
        new Rotation3d(0, -Units.rotationsToRadians(hood.getPosition()) - Units.degreesToRadians(18), 0)));

    Logger.recordOutput("ComponentsPoseArray", new Pose3d[] {
        intakePose,
        turretPose,
        hoodPose });
  }
}
