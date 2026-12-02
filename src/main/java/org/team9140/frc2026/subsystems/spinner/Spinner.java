package org.team9140.frc2026.subsystems.spinner;

import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.Constants;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

public class Spinner implements Mechanism {
    private SpinnerIO spinnerMotor;
    private SpinnerIOInputsAutoLogged inputs = new SpinnerIOInputsAutoLogged();

    public Spinner(SpinnerIO io) {
        this.spinnerMotor = io;
    }

    // manually call periodic in robot periodic
    public void periodic() {
        spinnerMotor.updateInputs(inputs);
        Logger.processInputs("Spinner", inputs);
    }

    public Command feed() {
        return this.run((coroutine) -> {
            spinnerMotor.runVoltage(Constants.Spinner.VOLTAGE);
        }).named("spinner feed");
    }

    public Command unjam() {
        return this.run((coroutine) -> {
            spinnerMotor.runVoltage(Constants.Spinner.REVERSE_VOLTAGE);
        }).named("spinner unjam");
    }

    public Command off() {
        return this.run((coroutine) -> {
            spinnerMotor.off();
        }).named("spinner off");
    }
}
