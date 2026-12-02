package org.team9140.frc2026.subsystems.roller;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.Constants;

public class Roller implements Mechanism {
    RollerIO roller;
    RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

    public Roller(RollerIO roller) {
        this.roller = roller;
    }

    // manually call in robot periodic
    public void periodic() {
        roller.updateInputs(inputs);
        Logger.processInputs("Roller", inputs);
    }

    public Command off() {
        return this.run((coroutine) -> {
            roller.off();
        }).named("roller off");
    }

    public Command intake() {
        return this.run((coroutine) -> {
            roller.runVoltage(Constants.Roller.INTAKING_ROLLER_VOLTAGE);
        }).named("roller intake");
    }

    public Command reverse() {
        return this.run((coroutine) -> {
            roller.runVoltage(-Constants.Roller.INTAKING_ROLLER_VOLTAGE);
        }).named("roller reverse");
    }
}
