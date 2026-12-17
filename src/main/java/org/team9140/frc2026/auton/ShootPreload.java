package org.team9140.frc2026.auton;

import static org.wpilib.units.Units.Seconds;

import org.team9140.frc2026.Robot;
import org.wpilib.command3.Command;
import org.wpilib.opmode.Autonomous;

@Autonomous
public class ShootPreload extends AutonTemplate {
    
    private final Robot robot;

    public ShootPreload(Robot robot) {
        super(robot);
        this.robot = robot;
    }

    @Override
    public Command generateAutonCommand() {
        return Command.noRequirements(coroutine -> {
            coroutine.fork(aimThenShootWhenReady());
            coroutine.wait(Seconds.of(15));
            coroutine.await(aimAndShootOff());
            coroutine.await(robot.extender.armOut());
        }).named("Shoot preload");
    }
}
