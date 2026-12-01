package org.team9140.lib;

import java.util.Optional;
import java.util.function.Supplier;

import com.ctre.phoenix6.StatusCode;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;

public class Util {
    private final static double EPSILON = 0.00000001;

    private static Alliance alliance = null;

    public static final Rotation2d NOROTATION = new Rotation2d();

    public static void updateAlliance() {
        alliance = MatchState.getAlliance().orElse(null);
    }

    public static Optional<Alliance> getAlliance() {
        if (alliance == null) updateAlliance();
        return Optional.ofNullable(alliance);
    }

    public static boolean epsilonEquals(double a, double b, double epsilon) {
        return Math.abs(a - b) < epsilon;
    }

    public static boolean epsilonEquals(double a, double b) {
        return epsilonEquals(a, b, EPSILON);
    }

    public static final double TRANSLATION_E = Units.inchesToMeters(1.5);
    public static final double ROTATION_E = Units.degreesToRadians(3);

    public static boolean epsilonEquals(Pose2d a, Pose2d b) {
        boolean transValid = a.getTranslation().getDistance(b.getTranslation()) < TRANSLATION_E;
        boolean rotValid = rotationEpsilonEquals(
                a.getRotation(), b.getRotation(), ROTATION_E);

        return transValid && rotValid;
    }

    public static boolean epsilonEquals(ChassisVelocities a, ChassisVelocities b) {
        return epsilonEquals(a.omega, b.omega, ROTATION_E) &&
               epsilonEquals(a.vx, b.vx, TRANSLATION_E) &&
               epsilonEquals(a.vy, b.vy, TRANSLATION_E);
    }

    public static boolean rotationEpsilonEquals(Rotation2d a, Rotation2d b, double epsilon) {
        return Math.abs(MathUtil.angleModulus(a.getRadians() - b.getRadians())) <= epsilon;
    }

    public static boolean rotationEpsilonEquals(Rotation2d a, Rotation2d b) {
        return rotationEpsilonEquals(a, b, Math.toRadians(5.0));
    }

    public static double clamp(double val, double limit) {
        if (val > limit) {
            return limit;
        } else return Math.max(val, -limit);
    }

    /** Attempts to run the command until no error is produced. */
    public static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
        for (int i = 0; i < maxAttempts; i++) {
            var error = command.get();
            if (error.isOK()) break;
        }
    }

    public static void tryUntilOk(Supplier<StatusCode> command) {
        tryUntilOk(5, command);
    }
}

