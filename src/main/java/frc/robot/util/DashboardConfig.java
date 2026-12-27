package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.subsystems.drivetrain.CommandSwerveDrivetrain;

public class DashboardConfig {

    private final Field2d field = new Field2d();
    private final CommandSwerveDrivetrain drivetrain;

    public DashboardConfig(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;
        SmartDashboard.putData("Field", field);
    }

    public void update() {
        Pose2d pose = drivetrain.getState().Pose;
        if (pose != null) {
            field.setRobotPose(pose);
        }

        SmartDashboard.putNumber("Match Time", DriverStation.getMatchTime());
    }
}
