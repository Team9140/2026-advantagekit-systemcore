package org.team9140.frc2026.subsystems.extender;

import org.wpilib.math.util.Units;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.Constants;
import org.team9140.lib.Util;

public class Extender implements Mechanism {
    ExtenderIO extender;
    ExtenderIOInputsAutoLogged inputs = new ExtenderIOInputsAutoLogged();

    @AutoLogOutput
    private double targetPosition;

    @AutoLogOutput
    public final Trigger atPosition = new Trigger(
            () -> Util.epsilonEquals(this.getPosition(), this.targetPosition,
                    Constants.Extender.TOLERANCE));

    public Extender(ExtenderIO extender) {
        this.extender = extender;
    }

    public double getPosition() {
        return inputs.intakePosition;
    }

    // manually call in robot periodic
    public void periodic() {
        extender.updateInputs(inputs);
        Logger.processInputs("Extender", inputs);
    }

    public Command armIn() {
        return this.run((coroutine) -> {
            targetPosition = Constants.Extender.ARM_IN_POSITION;
            extender.goToPosition(
                Constants.Extender.ARM_IN_POSITION, 
                Constants.Extender.ARM_IN_VELOCITY);
        }).named("arm in");
    }

    public Command armOut() {
        return this.run((coroutine) -> {
            targetPosition = Constants.Extender.ARM_OUT_POSITION;
            extender.goToPosition(
                Constants.Extender.ARM_OUT_POSITION, 
                Constants.Extender.ARM_OUT_VELOCITY);
        }).named("arm out");
    }

    public Command armOutForDepot() {
        return this.run((coroutine) -> {
            targetPosition = Constants.Extender.DEPOT_ARM_OUT_POSITION;
            extender.goToPosition(
                Constants.Extender.DEPOT_ARM_OUT_POSITION, 
                Constants.Extender.ARM_OUT_VELOCITY);
        }).named("arm out for depot");
    }

    private Command armInForJiggle() {
        return this.run((coroutine) -> {
            targetPosition = Constants.Extender.ARM_OUT_POSITION - Units.inchesToMeters(2);
            extender.goToPosition(
                targetPosition, 
                Constants.Extender.ARM_IN_VELOCITY);
        }).named("arm in for jiggle");
    }

    public Command jiggle() {
        return this.run((coroutine) -> {
            while (true) {
                coroutine.await(armInForJiggle());
                coroutine.waitUntil(atPosition);
                coroutine.await(armOut());
                coroutine.waitUntil(atPosition);
            }
        }).named("jiggle intake arm");
    }
}
