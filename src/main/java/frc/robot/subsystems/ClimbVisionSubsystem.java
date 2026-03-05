package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;

public class ClimbVisionSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = Constants.Vision.Climb.LIMELIGHT_NAME;

    private final NetworkTable limelightTable =
        NetworkTableInstance.getDefault().getTable(LIMELIGHT_NAME);

    private final NetworkTableEntry tvEntry = limelightTable.getEntry("tv");
    private final NetworkTableEntry txEntry = limelightTable.getEntry("tx");
    private final NetworkTableEntry tyEntry = limelightTable.getEntry("ty");
    private final NetworkTableEntry taEntry = limelightTable.getEntry("ta");
    private final NetworkTableEntry getPipeEntry = limelightTable.getEntry("getpipe");

    public boolean hasTarget() {
        return tvEntry.getDouble(0.0) == 1.0;
    }

    public double getTxDegrees() {
        return txEntry.getDouble(0.0);
    }

    public double getTaPercent() {
        return taEntry.getDouble(0.0);
    }

    public double getTyDegrees() {
        return tyEntry.getDouble(0.0);
    }

    public double getDistanceToTargetMeters() {
        if (!hasTarget()) {
            return Double.NaN;
        }

        double totalAngleDeg =
            Constants.Vision.Climb.CAMERA_PITCH_DEGREES + getTyDegrees();
        double tan = Math.tan(Math.toRadians(totalAngleDeg));
        if (Math.abs(tan) < 1e-6) {
            return Double.NaN;
        }

        return (Constants.Vision.Climb.TARGET_HEIGHT_METERS
            - Constants.Vision.Climb.CAMERA_HEIGHT_METERS) / tan;
    }

    public void setPipelineIndex(int pipelineIndex) {
        LimelightHelpers.setPipelineIndex(LIMELIGHT_NAME, pipelineIndex);
    }

    public int getActivePipelineIndex() {
        return (int) getPipeEntry.getDouble(0.0);
    }

    @Override
    public void periodic() {
        SmartDashboard.putBoolean("ClimbVision/HasTarget", hasTarget());
        SmartDashboard.putNumber("ClimbVision/TxDeg", getTxDegrees());
        SmartDashboard.putNumber("ClimbVision/TyDeg", getTyDegrees());
        SmartDashboard.putNumber("ClimbVision/Ta", getTaPercent());
        SmartDashboard.putNumber("ClimbVision/DistanceMeters", getDistanceToTargetMeters());
        SmartDashboard.putNumber("ClimbVision/Pipeline", getActivePipelineIndex());
    }
}
