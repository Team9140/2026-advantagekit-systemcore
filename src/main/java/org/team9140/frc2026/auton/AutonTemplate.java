package org.team9140.frc2026.auton;

import org.team9140.frc2026.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.opmode.PeriodicOpMode;

// our opmodes would extend this class so that it has all the default functionality
public abstract class AutonTemplate extends PeriodicOpMode {
    
    private final Robot robot;
    private final Command autonCommand;
    private final Trigger readyToShoot;

    public AutonTemplate(Robot robot) {
        this.robot = robot;
        this.readyToShoot = robot.hood.atPosition.and(robot.shooter.atVelocity).and(robot.turret.atPosition);
        this.autonCommand = generateAutonCommand();
    }

    // should return the command to schedule at start of autonomous
    public abstract Command generateAutonCommand();

    // default auton opmode functionality
    @Override
    public void start() {
        Scheduler.getDefault().schedule(autonCommand);
    }

    @Override
    public void end() {
        Scheduler.getDefault().schedule(this.everythingOff());
    }

    // helper methods
    public Command aimOn() {
        return robot.turret.aim().alongWith(robot.hood.aim(), robot.shooter.aim())
            .named("aim shooter");
    }

    public Command aimOff() {
        return robot.turret.off().alongWith(robot.hood.off(), robot.shooter.off())
            .named("stop aiming shooter");
    }

    public Command shootOn() {
        return robot.feeder.feed().alongWith(robot.spinner.feed()).named("shoot");
    }

    public Command shootOff() {
        return robot.feeder.reverseAndOff().alongWith(robot.spinner.off()).named("stop shooting");
    }

    public Command aimAndShootOff() {
        return shootOff().alongWith(aimOff()).named("stop aiming and shooting");
    }

    public Command aimThenShootWhenReady() {
        return Command.noRequirements(coroutine -> {
            coroutine.fork(this.aimOn());
            coroutine.waitUntil(this.readyToShoot);
            coroutine.fork(this.shootOn());
            coroutine.park(); // prevents it from ending immediately after starting to shoot
        }).named("aim and shoot forever when ready");
    }

    public Command everythingOff() {
        return aimAndShootOff().alongWith(robot.roller.off(), robot.extender.armOut())
            .named("turn all subsystems off");
    }
}
