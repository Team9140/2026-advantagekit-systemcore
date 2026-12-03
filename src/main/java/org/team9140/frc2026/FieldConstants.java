package org.team9140.frc2026;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class FieldConstants {
    public static final Field field = Field.loadField(Fields.DEFAULT_FIELD);
    public static final double FIELD_LENGTH = field.getFieldLength();
    public static final double FIELD_WIDTH = field.getFieldWidth();

    public static class Hub {

        public static final double width = 1.1938;
        public static final double height = 1.8288;

        public static final Pose2d CENTER_POINT = new Pose2d(
                field.getTagPose(26).get().getX() + width / 2.0,
                FIELD_WIDTH / 2.0, new Rotation2d(0));
        public static final Pose2d RED_CENTER_POINT = new Pose2d(
                field.getTagPose(4).get().getX() + width / 2.0,
                FIELD_WIDTH / 2.0, new Rotation2d(0));
    }

    public static class Tower {

        public static final double innerOpeningWidth = 0.81915;
        public static final double frontFaceX = 1.105154;

        public static final Pose2d CENTER_POINT = new Pose2d(
                frontFaceX, field.getTagPose(31).get().getY(), new Rotation2d(0));

        public static final Pose2d LEFT_UPRIGHT = new Pose2d(
                frontFaceX,
                (field.getTagPose(31).get().getY())
                        + innerOpeningWidth / 2
                        + 0.01905,
                new Rotation2d(0));

        public static final Pose2d RIGHT_UPRIGHT = new Pose2d(
                frontFaceX,
                (field.getTagPose(31).get().getY())
                        - innerOpeningWidth / 2
                        - 0.01905,
                new Rotation2d(0));

        public static final Pose2d RED_CENTER_POINT = new Pose2d(
                FIELD_LENGTH - frontFaceX,
                field.getTagPose(15).get().getY(),
                new Rotation2d(0));

        public static final Pose2d RED_LEFT_UPRIGHT = new Pose2d(
                FIELD_LENGTH - frontFaceX,
                (field.getTagPose(15).get().getY())
                        + innerOpeningWidth / 2
                        + 0.01905,
                new Rotation2d(0));
        public static final Pose2d RED_RIGHT_UPRIGHT = new Pose2d(
                FIELD_LENGTH - frontFaceX,
                (field.getTagPose(15).get().getY())
                        - innerOpeningWidth / 2
                        - 0.01905,
                new Rotation2d(0));
    }

    public static class Lines {
        public static final double BLUE_ALLIANCE_ZONE = field.getTagPose(26).get()
                .getX();
        public static final double RED_ALLIANCE_ZONE = field.getTagPose(10).get()
                .getX();
    }

    public static class FeedingPositions {
        public static final Pose2d FEEDING_POS_LOWER = new Pose2d(2, 3, new Rotation2d());
        public static final Pose2d FEEDING_POS_UPPER = new Pose2d(2, 5, new Rotation2d());
        public static final Pose2d FEEDING_POS_LOWER_RED = new Pose2d(FIELD_LENGTH - FEEDING_POS_LOWER.getX(), FEEDING_POS_LOWER.getY(), Rotation2d.k180deg);
        public static final Pose2d FEEDING_POS_UPPER_RED = new Pose2d(FIELD_LENGTH - FEEDING_POS_UPPER.getX(), FEEDING_POS_UPPER.getY(), Rotation2d.k180deg);
    }
}
