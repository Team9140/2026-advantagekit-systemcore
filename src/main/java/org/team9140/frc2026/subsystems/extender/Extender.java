package org.team9140.frc2026.subsystems.extender;

import org.wpilib.math.util.Units;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.WaitUntilCommand;
import org.wpilib.command2.button.Trigger;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.Constants;
import org.team9140.lib.Util;

public class Extender extends SubsystemBase{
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

    @Override
    public void periodic() {
        extender.updateInputs(inputs);
        Logger.processInputs("Extender", inputs);
    }

    public Command armIn() {
        return this.runOnce(() -> {
            targetPosition = Constants.Extender.ARM_IN_POSITION;
            extender.goToPosition(
                Constants.Extender.ARM_IN_POSITION, 
                Constants.Extender.ARM_IN_VELOCITY);
        });
    }

    public Command armOut() {
        return this.runOnce(() -> {
            targetPosition = Constants.Extender.ARM_OUT_POSITION;
            extender.goToPosition(
                Constants.Extender.ARM_OUT_POSITION, 
                Constants.Extender.ARM_OUT_VELOCITY);
        });
    }

    public Command armOutForDepot() {
        return this.runOnce(() -> {
            targetPosition = Constants.Extender.DEPOT_ARM_OUT_POSITION;
            extender.goToPosition(
                Constants.Extender.DEPOT_ARM_OUT_POSITION, 
                Constants.Extender.ARM_OUT_VELOCITY);
        });
    }

    private Command armInForJiggle() {
        return this.runOnce(() -> {
            targetPosition = Constants.Extender.ARM_OUT_POSITION - Units.inchesToMeters(2);
            extender.goToPosition(
                targetPosition, 
                Constants.Extender.ARM_IN_VELOCITY);
        });
    }

    public Command jiggle() {
        return armInForJiggle()
            .andThen(new WaitUntilCommand(atPosition))
            .andThen(armOut())
            .andThen(new WaitUntilCommand(atPosition))
            .repeatedly();
    }
}
