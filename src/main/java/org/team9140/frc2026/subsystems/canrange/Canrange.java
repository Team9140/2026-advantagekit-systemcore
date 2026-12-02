package org.team9140.frc2026.subsystems.canrange;

import org.littletonrobotics.junction.Logger;
import org.team9140.frc2026.Constants;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;

public class Canrange implements Mechanism {
    CanrangeIO canrange;
    CanrangeIOInputsAutoLogged inputs = new CanrangeIOInputsAutoLogged();

    public final Trigger canrangeIsFull;

    public Canrange(CanrangeIO canrange) {
        this.canrange = canrange;
        canrangeIsFull = new Trigger(() -> {
            return inputs.distance < Constants.Canrange.CANRANGE_FULL_THRESHOLD;
        });
    }

    // must call manually in robot periodic
    public void periodic() {
        canrange.updateInputs(inputs);
        Logger.processInputs("Canrange", inputs);
    }
}
