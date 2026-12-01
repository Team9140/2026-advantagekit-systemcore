package org.team9140.frc2026.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public interface SwerveDriveIO {

    @AutoLog
    static class SwerveDriveIOInputs extends SwerveDriveState{
        public SwerveDriveIOInputs() {
            ModuleStates = new SwerveModuleState[4];
            ModuleTargets = new SwerveModuleState[4];
            ModulePositions = new SwerveModulePosition[4];
        }
    }

    default void updateInputs(SwerveDriveIOInputs inputs) {}

    default void setControl(SwerveRequest request) {}

    default void addVisionMeasurement(
            Pose2d visionRobotPoseMeters,
            double fpgaTimestampSeconds,
            Matrix<N3, N1> visionMeasurementStdDevs) {}
    
    default void resetPose(Pose2d pose) {};
} 
