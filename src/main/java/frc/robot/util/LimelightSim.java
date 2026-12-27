package frc.robot.util;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.Timer;

public class LimelightSim {

    // Tahmini değerler, gerçek kameraya göre değiştirin
    private static final Transform3d kRobotToCamera = new Transform3d(
            0.25, 0.0, 0.5, new Rotation3d(0.0, Units.degreesToRadians(-20.0), 0.0));
    private static final double kHorizontalFovDeg = 63.3;
    private static final double kVerticalFovDeg = 49.7;
    private static final double kMaxDistanceMeters = 5.0;
    private static final double kMaxTagAngleDeg = 65.0;

    private final DoubleArrayPublisher framePub = NetworkTableInstance.getDefault().getTable("limelight")
            .getDoubleArrayTopic("botpose_orb_wpiblue").publish(PubSubOption.keepDuplicates(true));

    public void update(SwerveDriveState state) {
        Pose3d robot = new Pose3d(state.Pose);
        Pose3d camera = robot.transformBy(kRobotToCamera);

        List<double[]> tags = new ArrayList<>();
        for (AprilTag tag : VisionTelemetry.kTagLayout.getTags()) {
            Translation3d toTag = new Transform3d(camera, tag.pose).getTranslation();
            Translation3d toCamera = new Transform3d(tag.pose, camera).getTranslation();
            double distance = toTag.getNorm();
            double tx = Math.toDegrees(Math.atan2(-toTag.getY(), toTag.getX()));
            double ty = Math.toDegrees(Math.atan2(toTag.getZ(), toTag.getX()));
            double tagAngle = Math.toDegrees(Math.acos(toCamera.getX() / distance));

            if (distance < kMaxDistanceMeters && tagAngle < kMaxTagAngleDeg
                    && Math.abs(tx) < kHorizontalFovDeg / 2 && Math.abs(ty) < kVerticalFovDeg / 2) {
                double robotDistance = tag.pose.getTranslation().getDistance(robot.getTranslation());
                tags.add(new double[] { tag.ID, tx, ty, 0, distance, robotDistance, 0 });
            }
        }

        double[] frame = new double[11 + 7 * tags.size()];
        if (!tags.isEmpty()) {
            frame[0] = state.Pose.getX();
            frame[1] = state.Pose.getY();
            frame[5] = state.Pose.getRotation().getDegrees();
            frame[7] = tags.size();
            frame[9] = tags.stream().mapToDouble(tag -> tag[4]).average().getAsDouble();
            for (int i = 0; i < tags.size(); i++) {
                System.arraycopy(tags.get(i), 0, frame, 11 + 7 * i, 7);
            }
        }

        double fpgaSeconds = state.Timestamp - Utils.getCurrentTimeSeconds() + Timer.getFPGATimestamp();
        framePub.set(frame, (long) (fpgaSeconds * 1e6));
    }
}
