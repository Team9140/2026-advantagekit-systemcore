package org.team9140.frc2026.subsystems.drive;

import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Volts;

import java.util.Optional;
import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.Constants.Drive;
import org.team9140.frc2026.helpers.LookUpAimAlign;
import org.team9140.lib.Util;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.SwerveDriveBrake;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;

import choreo.trajectory.SwerveSample;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.driverstation.Alliance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.Units;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.sysid.SysIdRoutine;

public class CommandSwerveDrivetrain implements Mechanism {
    private SwerveDriveIO drivetrain;
    private SwerveDriveIOInputsAutoLogged inputs = new SwerveDriveIOInputsAutoLogged();

    private final SwerveRequest.FieldCentric drive;
    private final SwerveRequest.FieldCentric auton;
    private final SwerveDriveBrake xBrake;

    private final PhoenixPIDController autonXController;
    private final PhoenixPIDController autonYController;
    private final PhoenixPIDController autonHeadingController;

    @AutoLogOutput
    private Pose2d autonTargetPose = new Pose2d();
    private Field2d robotField2d = new Field2d();
    @AutoLogOutput
    public final Trigger reachedAutonPose;
    @AutoLogOutput
    private double driveAutonXerror;
    @AutoLogOutput
    private double driveAutonYerror;
    @AutoLogOutput
    private double driveAutonThetaError;

    /* Swerve requests to apply during SysId characterization */
    private final SwerveRequest.SysIdSwerveTranslation translationCharacterization;
    private final SwerveRequest.SysIdSwerveSteerGains steerCharacterization;
    private final SwerveRequest.SysIdSwerveRotation rotationCharacterization;

    @SuppressWarnings("unused")
    private final SysIdRoutine sysIdRoutineTranslation;

    @SuppressWarnings("unused")
    private final SysIdRoutine sysIdRoutineSteer;

    @SuppressWarnings("unused")
    private final SysIdRoutine sysIdRoutineRotation;

    // the one we actually are testing
    private SysIdRoutine sysIdRoutineToApply;

    public CommandSwerveDrivetrain(SwerveDriveIO io) {
        this.drivetrain = io;

        drive = new SwerveRequest.FieldCentric()
            .withDeadband(Drive.MIN_TELEOP_VELOCITY)
            .withRotationalDeadband(Drive.MIN_TELEOP_ROTATION)
            .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
            .withDriveRequestType(DriveRequestType.Velocity);

        auton = new SwerveRequest.FieldCentric()
            .withDeadband(Drive.MIN_AUTON_VELOCITY)
            .withRotationalDeadband(Drive.MIN_AUTON_ROTATION)
            .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
            .withDriveRequestType(DriveRequestType.Velocity);
        
        xBrake = new SwerveDriveBrake();
        
        autonXController = new PhoenixPIDController(Drive.X_CONTROLLER_P,
            Drive.X_CONTROLLER_I, Drive.X_CONTROLLER_D);
        autonYController = new PhoenixPIDController(Drive.Y_CONTROLLER_P,
            Drive.Y_CONTROLLER_I, Drive.Y_CONTROLLER_D);
        autonHeadingController = new PhoenixPIDController(Drive.HEADING_CONTROLLER_P,
            Drive.HEADING_CONTROLLER_I, Drive.HEADING_CONTROLLER_D);
        autonHeadingController.enableContinuousInput(-Math.PI, Math.PI);

        reachedAutonPose = new Trigger(() -> Util.epsilonEquals(autonTargetPose, inputs.Pose))
            .debounce(Units.Seconds.of(0.25), DebounceType.BOTH);
        
        /* Swerve requests to apply during SysId characterization */
        translationCharacterization = new SwerveRequest.SysIdSwerveTranslation();
        steerCharacterization = new SwerveRequest.SysIdSwerveSteerGains();
        rotationCharacterization = new SwerveRequest.SysIdSwerveRotation();

        /*
         * SysId routine for characterizing translation. This is used to find PID gains
         * for the drive motors.
         */
        sysIdRoutineTranslation = new SysIdRoutine(
            new SysIdRoutine.Config(
                    null, // Use default ramp rate (1 V/s)
                    Volts.of(4), // Reduce dynamic step voltage to 4 V to prevent brownout
                    null, // Use default timeout (10 s)
                    // Log state with SignalLogger class
                    state -> Logger.recordOutput("SysIdTranslation_State", state.toString())),
            new SysIdRoutine.SysIdMechanism(
                    output -> drivetrain.setControl(translationCharacterization.withVolts(output)),
                    null,
                    this));
        
        /*
         * SysId routine for characterizing steer. This is used to find PID gains for
         * the steer motors.
         */ 
        sysIdRoutineSteer = new SysIdRoutine(
            new SysIdRoutine.Config(
                    Volts.of(3).per(Second), // Use default ramp rate (1 V/s)
                    Volts.of(7), // Use dynamic voltage of 7 V
                    null, // Use default timeout (10 s)
                    // Log state with SignalLogger class
                    state -> Logger.recordOutput("SysIdSteer_State", state.toString())),
            new SysIdRoutine.SysIdMechanism(
                    volts -> drivetrain.setControl(steerCharacterization.withVolts(volts)),
                    null,
                    this));
        
        /*
         * SysId routine for characterizing rotation.
         * This is used to find PID gains for the FieldCentricFacingAngle
         * HeadingController.
         * See the documentation of SwerveRequest.SysIdSwerveRotation for info on
         * importing the log to SysId.
         */
        sysIdRoutineRotation = new SysIdRoutine(
            new SysIdRoutine.Config(
                    /* This is in radians per second², but SysId only supports "volts per second" */
                    Volts.of(Math.PI / 6).per(Second),
                    /* This is in radians per second, but SysId only supports "volts" */
                    Volts.of(Math.PI),
                    null, // Use default timeout (10 s)
                    // Log state with SignalLogger class
                    state -> Logger.recordOutput("SysIdRotation_State", state.toString())),
            new SysIdRoutine.SysIdMechanism(
                    output -> {
                        /* output is actually radians per second, but SysId only supports "volts" */
                        drivetrain.setControl(rotationCharacterization.withRotationalRate(output.in(Volts)));
                        /* also log the requested output for SysId */
                        Logger.recordOutput("Rotational_Rate", output.in(Volts));
                    },
                    null,
                    this));
        
        sysIdRoutineToApply = sysIdRoutineTranslation;
    }

    // must be manually called in robot periodic
    public void periodic() {
        drivetrain.updateInputs(inputs);
        Logger.processInputs("Drivetrain", inputs);
        robotField2d.setRobotPose(inputs.Pose);
        Telemetry.log("Robot on field", robotField2d);

        Logger.recordOutput("Distance to Hub Center", inputs.Pose.getTranslation().getDistance(LookUpAimAlign.getHub().getTranslation()));

        driveAutonXerror = autonTargetPose.getX() - inputs.Pose.getX();
        driveAutonYerror = autonTargetPose.getY() - inputs.Pose.getY();
        driveAutonThetaError = autonTargetPose.getRotation().getRotations() - inputs.Pose.getRotation().getRotations();
    }

    /**
     * Runs the SysId Quasistatic test in the given direction for the routine
     * specified by {@link #m_sysIdRoutineToApply}.
     *
     * @param direction Direction of the SysId Quasistatic test
     * @return Command to run
     */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdRoutineToApply.quasistatic(direction);
    }

    /**
     * Runs the SysId Dynamic test in the given direction for the routine
     * specified by {@link #m_sysIdRoutineToApply}.
     *
     * @param direction Direction of the SysId Dynamic test
     * @return Command to run
     */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdRoutineToApply.dynamic(direction);
    }

    // We can add more getters if needed
    public Pose2d getDrivetrainPose() {
        return inputs.Pose;
    }

    public Rotation2d getRotation() {
        return getDrivetrainPose().getRotation();
    }

    public ChassisVelocities getDrivetrainSpeeds() {
        return inputs.Velocity;
    }

    public void resetPose(Pose2d pose) {
        drivetrain.resetPose(pose);
    }

    private double startTime = 0.0;

    private Command drive(DoubleSupplier leftStickX, DoubleSupplier leftStickY, DoubleSupplier rightStickX, double teleopVelocityMultiplier) {
        return this.run((coroutine) -> {
            startTime = Utils.getMonotonicTimeSeconds();
            while(true) {
                double vX = teleopVelocityMultiplier * Drive.MAX_TELEOP_VELOCITY
                    * MathUtil.applyDeadband(-leftStickY.getAsDouble(), Drive.CONTROLLER_DEADBAND);
                double vY = teleopVelocityMultiplier * Drive.MAX_TELEOP_VELOCITY
                    * MathUtil.applyDeadband(-leftStickX.getAsDouble(), Drive.CONTROLLER_DEADBAND);
                double omega = Drive.MAX_TELEOP_ROTATION * MathUtil.applyDeadband(-rightStickX.getAsDouble(), Drive.CONTROLLER_DEADBAND);

                if (vX == 0.0 && vY == 0.0 && omega == 0) {
                    if (Utils.getMonotonicTimeSeconds() - startTime >= Drive.BRAKE_IDLE_TIME) {
                        drivetrain.setControl(xBrake);
                        return;
                    }
                } else {
                    startTime = Utils.getMonotonicTimeSeconds();
                }

                if (Optional.of(Alliance.RED).equals(Util.getAlliance())) {
                    vX = -1 * vX;
                    vY = -1 * vY;
                }
                drivetrain.setControl(this.drive
                        .withVelocityX(vX)
                        .withVelocityY(vY)
                        .withRotationalRate(omega));
                coroutine.yield();
            }
        }).named("regular drive");
    }

    public Command teleopDrive(DoubleSupplier leftStickX, DoubleSupplier leftStickY, DoubleSupplier rightStickX) {
        return drive(leftStickX, leftStickY, rightStickX, 1);
    }

    public Command shootingDrive(DoubleSupplier leftStickX, DoubleSupplier leftStickY, DoubleSupplier rightStickX) {
        return drive(leftStickX, leftStickY, rightStickX, Drive.TELEOP_SHOOTING_VELOCITY_MULTIPLIER);
    }

    public Command stop() {
        return this.run((coroutine) -> drivetrain.setControl(this.drive
                .withVelocityX(0)
                .withVelocityY(0)
                .withRotationalRate(0)))
                .named("stop");
    }

    /**
     * Follows the given field-centric path sample with PID and applies any
     * velocities as feed forwards.
     *
     * @param sample Provides sample to execute.
     */
    public void followSample(SwerveSample sample) {
        Pose2d currPose = inputs.Pose;
        Pose2d target = sample.getPose();

        this.autonTargetPose = target;

        double currentTime = Utils.getCurrentTimeSeconds();

        double vx = 0.0, vy = 0.0, omega = 0.0;
        vx = sample.vx + this.autonXController.calculate(currPose.getX(), target.getX(), currentTime);
        vy = sample.vy + this.autonYController.calculate(currPose.getY(), target.getY(), currentTime);
        omega = sample.omega + this.autonHeadingController.calculate(currPose.getRotation().getRadians(),
                target.getRotation().getRadians(), currentTime);

        drivetrain.setControl(this.auton
                .withRotationalRate(omega)
                .withVelocityX(vx)
                .withVelocityY(vy));
    }

    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double fpgaTimestampSeconds,
            Matrix<N3, N1> visionMeasurementStdDevs) {
        drivetrain.addVisionMeasurement(visionRobotPoseMeters, fpgaTimestampSeconds, visionMeasurementStdDevs);
    }
}
