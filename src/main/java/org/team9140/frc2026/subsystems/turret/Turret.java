package org.team9140.frc2026.subsystems.turret;

import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.Constants;
import org.team9140.frc2026.helpers.LookUpAimAlign;
import org.team9140.lib.Util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;

public class Turret implements Mechanism {
    TurretIO turretMotor;
    TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
    
    @AutoLogOutput
    private double targetPosition;
    @AutoLogOutput
    public final Trigger atPosition = new Trigger(
            () -> Util.epsilonEquals(this.getPosition(),
                    targetPosition, Units.degreesToRotations(15.0)));

    public Turret(TurretIO io) {
        this.turretMotor = io;
    }

    // manually call in robot periodic
    public void periodic() {
        turretMotor.updateInputs(inputs);
        Logger.processInputs("Turret", inputs);

        Pose2d turretPos = robotPoseSupplier.get().plus(Constants.Turret.POSITION_TO_ROBOT);
        turretPos = turretPos.plus(new Transform2d(new Translation2d(),
                            new Rotation2d(this.getPosition() * 2 * Math.PI)));
        Logger.recordOutput("Turret Position Visualized", turretPos);

    }

    public double getPosition() {
        return inputs.turretAngleRotations;
    }

    private Command manualAdjust(boolean left) {
        return this.run((coroutine) -> {
            this.targetPosition = 0.0;
            turretMotor.runVoltage(
                left ? Constants.Turret.ADJUST_VOLTAGE : -Constants.Turret.ADJUST_VOLTAGE);
        }).named("manually move turret " + ((left) ? "left" : "right"));
    }

    public Command adjustLeft() {
        return manualAdjust(true);
    }

    public Command adjustRight() {
        return manualAdjust(false);
    }

    public Command brake() {
        return this.run((coroutine) -> {
            turretMotor.brake();
        }).named("turret brake");
    }

    public Command off() {
        return this.run((coroutine) -> {
            turretMotor.moveToPosition(0);
            this.targetPosition = 0.0;
        }).named("turret off");
    }

    private Supplier<Pose2d> robotPoseSupplier;
    private Supplier<ChassisVelocities> robotSpeedsSupplier;

    public void setRobotDataSuppliers(Supplier<Pose2d> robotPose, Supplier<ChassisVelocities> robotSpeeds) {
        this.robotPoseSupplier = robotPose;
        this.robotSpeedsSupplier = robotSpeeds;
    }

    public Command aim(Supplier<Translation2d> targetTranslation) {
        return this.run((coroutine) -> {
            while (true) {
                Pose2d turretPose = this.robotPoseSupplier.get();

                Translation2d targetPose = targetTranslation.get();
                boolean isPassing = !targetPose.equals(LookUpAimAlign.getHub().getTranslation());

                targetPose = LookUpAimAlign.getEffectivePose(turretPose,
                        targetPose, this.robotSpeedsSupplier.get(), isPassing);
                
                double yaw = LookUpAimAlign.yawAngleToPos(turretPose, targetPose) / (2.0 * Math.PI);

                if (getPosition() > 0 && yaw < -160.0 / 360.0) {
                    yaw += 1;
                } else if (getPosition() < 0 && yaw > 160.0 / 360.0) {
                    yaw -= 1;
                }
                targetPosition = yaw;
                turretMotor.moveToPosition(targetPosition);
                coroutine.yield();
            }
        }).named("aim turret at target");
    }

    public Command aim() {
        return aim(() -> LookUpAimAlign.getZone(robotPoseSupplier.get()).getTranslation());
    }    
}
