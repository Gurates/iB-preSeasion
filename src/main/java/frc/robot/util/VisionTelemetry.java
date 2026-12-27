package frc.robot.util;

import java.util.Arrays;
import java.util.Objects;
import java.util.Optional;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.LimelightHelpers.PoseEstimate;

public class VisionTelemetry {

    static final AprilTagFieldLayout kTagLayout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    private static final double kMaxFrameAgeSeconds = 0.25;

    private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Vision");
    private final StructArrayPublisher<Pose3d> tagPub = table.getStructArrayTopic("VisibleTags", Pose3d.struct).publish();
    private final IntegerArrayPublisher tagIdPub = table.getIntegerArrayTopic("VisibleTagIds").publish();
    private final StructArrayPublisher<Pose2d> posePub = table.getStructArrayTopic("LimelightPose", Pose2d.struct).publish();

    public void update(PoseEstimate estimate) {
        boolean fresh = estimate != null && estimate.tagCount > 0
                && Timer.getFPGATimestamp() - estimate.timestampSeconds < kMaxFrameAgeSeconds;

        long[] ids = fresh
                ? Arrays.stream(estimate.rawFiducials).filter(Objects::nonNull).mapToLong(tag -> tag.id).toArray()
                : new long[0];

        tagIdPub.set(ids);
        tagPub.set(Arrays.stream(ids)
                .mapToObj(id -> kTagLayout.getTagPose((int) id))
                .flatMap(Optional::stream)
                .toArray(Pose3d[]::new));
        posePub.set(fresh ? new Pose2d[] { estimate.pose } : new Pose2d[0]);
    }
}
