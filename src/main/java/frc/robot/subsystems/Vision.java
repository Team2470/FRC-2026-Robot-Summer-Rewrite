package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.wpilibj.DriverStation.Alliance.Blue;
import static frc.robot.utils.VisionConstants.ANGULAR_VELOCITY_THRESHOLD;
import static frc.robot.utils.VisionConstants.APRILTAG_AMBIGUITY_THRESHOLD;
import static frc.robot.utils.VisionConstants.CAMERA_NAMES;
import static frc.robot.utils.VisionConstants.DOUBLE_TAG_STD_DEVS;
import static frc.robot.utils.VisionConstants.LIMELIGHT_BLUE_PIPELINE;
import static frc.robot.utils.VisionConstants.LIMELIGHT_RED_PIPELINE;
import static frc.robot.utils.VisionConstants.MULTI_TAG_STD_DEVS;
import static frc.robot.utils.VisionConstants.ROBOT_TO_CAMERA_TRANSFORMS;
import static frc.robot.utils.VisionConstants.SINGLE_TAG_STD_DEVS;
import static frc.robot.utils.VisionConstants.TAG_DISTANCE_THRESHOLD;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.utils.LimelightHelpers;
import frc.robot.utils.LimelightHelpers.PoseEstimate;
import frc.robot.utils.VisionMeasurementConsumer;

import java.util.function.Supplier;

public class Vision extends SubsystemBase {

private final VisionMeasurementConsumer VisionMeasurementConsumer;
private final Supplier<AngularVelocity> robotAngularVelocitySupplier;
// private final Map<String, StructPublisher<Pose3d>> visionPosePublishers;

private Matrix<N3, N1> std_devs;

public Vision(
    VisionMeasurementConsumer addVisionMeasurement,
    Supplier<AngularVelocity> angularVelocitySupplier) {
        this.VisionMeasurementConsumer = addVisionMeasurement;
        this.robotAngularVelocitySupplier = angularVelocitySupplier;

        for (int i = 0; i < CAMERA_NAMES.length; i++) {
            String cameraName = CAMERA_NAMES[i];
            LimelightHelpers.setCameraPose_RobotSpace(
                cameraName,
                ROBOT_TO_CAMERA_TRANSFORMS[i].getX(),
                ROBOT_TO_CAMERA_TRANSFORMS[i].getY(),
                ROBOT_TO_CAMERA_TRANSFORMS[i].getZ(),
                ROBOT_TO_CAMERA_TRANSFORMS[i].getRotation().getMeasureX().in(Degrees),
                ROBOT_TO_CAMERA_TRANSFORMS[i].getRotation().getMeasureY().in(Degrees),
                ROBOT_TO_CAMERA_TRANSFORMS[i].getRotation().getMeasureZ().in(Degrees));
        }
    }

    @Override
    public void periodic() {
        if (RobotState.isDisabled()) {
            periodicDisabled();
        }
        //TODO QuestNav periodic goes here
        AngularVelocity robotAngularVelocity = robotAngularVelocitySupplier.get();
        if (robotAngularVelocity.lt(ANGULAR_VELOCITY_THRESHOLD.unaryMinus())
            || robotAngularVelocity.gt(ANGULAR_VELOCITY_THRESHOLD)) {
            return;
        }
        periodiclimelight();
    }

    private boolean isValidPoseEstimate(PoseEstimate poseEstimate) {
        return poseEstimate != null
            // && poseEstimate.tagCount >= 2
            && (poseEstimate.tagCount >= 2
                || (poseEstimate.tagCount == 1 && poseEstimate.rawFiducials[0].ambiguity <= APRILTAG_AMBIGUITY_THRESHOLD))
            && isValidFieldTranslation(poseEstimate.pose.getTranslation()) //TODO add function to vision constants
            && poseEstimate.avgTagDist < TAG_DISTANCE_THRESHOLD.in(Meters);
    }

    private void checkStdDevs(int NumTags) {
        switch(NumTags) {
            case 1:
                std_devs = SINGLE_TAG_STD_DEVS;
                break;
            case 2:
                std_devs = DOUBLE_TAG_STD_DEVS;
                break;
            default:
                std_devs = MULTI_TAG_STD_DEVS;
                break;
        }
    }

    private void periodicDisabled() {
        boolean isBlueAlliance = DriverStation.getAlliance().orElse(Blue) == Blue;
        for (String cameraName : CAMERA_NAMES) {
            if (isBlueAlliance) {
                LimelightHelpers.setPipelineIndex(cameraName, LIMELIGHT_BLUE_PIPELINE);
            } else {
                LimelightHelpers.setPipelineIndex(cameraName, LIMELIGHT_RED_PIPELINE);
            }
        }
    }

    private void periodiclimelight() {
        for (String cameraName : CAMERA_NAMES) {
            PoseEstimate poseEstimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(cameraName);
            if (isValidPoseEstimate(poseEstimate)) {
                //visionPosePublishers.get(cameraName).set(poseEstimate.pose);
                checkStdDevs(poseEstimate.tagCount);
                VisionMeasurementConsumer.addVisionMeasurement(
                    poseEstimate.pose, //TODO Check why pose is 2D rather than 3D (7028)
                    poseEstimate.timestampSeconds,
                    std_devs);
            }
        }
    }
}
