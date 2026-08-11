package frc.robot.utils;

import static edu.wpi.first.math.util.Units.degreesToRadians;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Inches;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.AngularVelocity;


public class VisionConstants {
    //TODO: Change camera names
    public static final String[] CAMERA_NAMES = {"limelight-shooter", "limelight-intake"};
    //TODO: Update values, make sure in same order as camera names
    public static final Transform3d[] ROBOT_TO_CAMERA_TRANSFORMS = new Transform3d[] {
        new Transform3d(
            new Translation3d(Inches.of(-6.0), Inches.of(-14.0), Inches.of(15.0)),
            new Rotation3d(0.0, degreesToRadians(16.0), Math.PI / 2.0)),
        new Transform3d(
            new Translation3d(Inches.of(-6.0), Inches.of(-14.0), Inches.of(15.0)),
            new Rotation3d(0.0, degreesToRadians(16.0), Math.PI / 2.0))};

    public static final int LIMELIGHT_BLUE_PIPELINE = 0;
    public static final int LIMELIGHT_RED_PIPELINE = 1;

    //The standard deviations of our vision estimated poses
    public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(2.0, 2.0, 8.0);
    public static final Matrix<N3, N1> DOUBLE_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, 1.0);
    public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.1, 0.1, 0.5);

    //Uncertainty threshold for single tag poses
    public static final double APRILTAG_AMBIGUITY_THRESHOLD = 0.3;

    //Max average distance for tag measurements
    public static final Distance TAG_DISTANCE_THRESHOLD = Meters.of(3.5);

    //Max rotational velocity to still accept limelight values
    public static final AngularVelocity ANGULAR_VELOCITY_THRESHOLD = DegreesPerSecond.of(720);

    

}
