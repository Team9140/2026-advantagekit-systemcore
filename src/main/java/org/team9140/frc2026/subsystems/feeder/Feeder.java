package org.team9140.frc2026.subsystems.feeder;

import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.Constants;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.Units;

public class Feeder implements Mechanism {
    private FeederIO feederMotor;
    private FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();

    public Feeder(FeederIO io) {
        this.feederMotor = io;
    }

    // call manually in robot periodic
    public void periodic() {
        feederMotor.updateInputs(inputs);
        Logger.processInputs("Feeder", inputs);
    }

    public Command feed() {
        return this.run((coroutine) -> {
            feederMotor.runVoltage(Constants.Feeder.VOLTAGE);
        }).named("feeder feeds");
    }

    public Command unjam() {
        return this.run((coroutine) -> {
            feederMotor.runVoltage(-Constants.Feeder.VOLTAGE);
        }).named("feeder unjams");
    }

    public Command off() {
        return this.run((coroutine) -> {
            feederMotor.off();
        }).named("feeder");
    }

    public Command reverseAndOff() {
        return this.run((coroutine) -> {
            coroutine.await(unjam());
            coroutine.wait(Units.Seconds.of(Constants.Feeder.REVERSE_FEEDER_TIME));
            coroutine.await(off());
        }).named("reverse and off feeder");
    }
}
