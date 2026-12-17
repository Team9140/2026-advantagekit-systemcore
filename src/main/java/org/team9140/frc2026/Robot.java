// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.team9140.frc2026;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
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
import org.team9140.lib.Util;

import com.ctre.phoenix6.SignalLogger;

import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;
import org.wpilib.telemetry.Telemetry;

public class Robot extends LoggedOpModeRobot {
  // Subsystem declarations
  public final Roller roller;
  public final Extender extender;
  public final Turret turret;
  public final Hood hood;
  public final Shooter shooter;
  public final Spinner spinner;
  public final Feeder feeder;
  public final Vision vision;
  public final CommandSwerveDrivetrain drivetrain;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    Logger.recordMetadata("ProjectName", "2026-TRI-V3");

    switch (Constants.currentMode) {
      case REAL -> {
        Logger.addDataReceiver(new WPILOGWriter("/home/lvuser/logs"));
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> {
        Logger.addDataReceiver(new NT4Publisher());
      }
      case REPLAY -> {
        setUseTiming(false); // Makes replay run as fast as possible
        String logPath = LogFileUtil.findReplayLog();

        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }

    Logger.start();
    // Lets us see what commands are running at any given time.
    Telemetry.log("Scheduler", Scheduler.getDefault());
    // turn off signal logger since we're using akit
    SignalLogger.enableAutoLogging(false);

    // Instantiate our subsystems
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

    Scheduler.getDefault().addPeriodic(this::runPeriodics);
  }

  public void runPeriodics() {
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
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler. 
    Scheduler.getDefault().run();
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {
    Scheduler.getDefault().cancelAll();
  }

  @Override
  public void disabledPeriodic() {
    Util.updateAlliance();
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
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
