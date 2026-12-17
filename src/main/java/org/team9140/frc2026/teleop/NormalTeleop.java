package org.team9140.frc2026.teleop;

import static org.wpilib.units.Units.Seconds;

import org.littletonrobotics.junction.AutoLogOutput;
import org.team9140.frc2026.Constants;
import org.team9140.frc2026.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.TunableInt;
import org.wpilib.tunable.Tunables;

@Teleop
public class NormalTeleop extends PeriodicOpMode{
    
    private final CommandXboxController controller;
    @AutoLogOutput
    private final Trigger readyToShoot;

    public NormalTeleop(Robot robot) {
        controller = new CommandXboxController(0);

        Command normalDriveCommand = robot.drivetrain.teleopDrive(controller::getLeftX, controller::getLeftY,
        controller::getRightX);
        robot.drivetrain.setDefaultCommand(normalDriveCommand);

        readyToShoot = robot.hood.atPosition.and(robot.shooter.atVelocity).and(robot.turret.atPosition);

        Trigger wantAim = this.controller.rightTrigger(0.3).debounce(
            Seconds.of(Constants.Turret.TURN_SHOOTER_OFF_TIME),
            DebounceType.FALLING);
        Trigger wantShoot = this.controller.rightTrigger(0.9);

        Command aimOnCommand = robot.turret.aim().alongWith(robot.shooter.aim()).alongWith(robot.hood.aim()).named("aim on");
        Command aimOffCommand = robot.turret.off().alongWith(robot.shooter.off()).alongWith(robot.hood.off()).named("aim off");
        wantAim.onTrue(aimOnCommand).onFalse(aimOffCommand);
        wantAim.whileTrue(robot.drivetrain.shootingDrive(controller::getLeftX, controller::getLeftY, controller::getRightX));

        Command shootOnCommand = robot.spinner.feed().alongWith(robot.feeder.feed()).named("shoot on");
        Command shootOffCommand = robot.spinner.off().alongWith(robot.feeder.reverseAndOff()).named("shoof off");
        wantShoot.and(readyToShoot).onTrue(shootOnCommand).onFalse(shootOffCommand);

        Trigger wantIntake = this.controller.rightBumper();

        wantShoot.and(wantIntake)
            .onTrue(robot.extender.armOut().andThen(robot.roller.intake()).named("intake"));

        wantShoot.and(wantIntake.negate())
            .onTrue(robot.roller.intake().andThen(robot.extender.jiggle()).named("intake jiggle"));

        wantShoot.negate().and(wantIntake)
            .onTrue(robot.extender.armOut().andThen(robot.roller.intake()).named("intake"));

        wantShoot.negate().and(wantIntake.negate())
            .onTrue(robot.extender.armOut().andThen(robot.roller.off()).named("intake out and off"));

        controller.leftBumper().onTrue(robot.extender.armIn());

        TunableInt tuningRPM = Tunables.addInt("tuning RPM", 2500);
        TunableDouble tuningAngle = Tunables.addDouble("tuning angle", 24.0);
        Command tuningCommand = robot.turret.off()
            .alongWith(robot.shooter.tuning(() -> tuningRPM.get()))
            .alongWith(robot.hood.tuning(() -> tuningAngle.get())).named("whole shooter to tuning values");
        this.controller.y().onTrue(tuningCommand).onFalse(aimOffCommand);
        this.controller.x().onTrue(shootOnCommand).onFalse(shootOffCommand);
    }
    
}
