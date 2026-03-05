package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ClimbVisionSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class DriveToClimbDistanceCommand extends Command {

    private static final double DISTANCE_TOLERANCE_METERS = 0.05;
    private static final double TX_TOLERANCE_DEG = 2.0;
    private static final int REQUIRED_STABLE_CYCLES = 5;
    private static final double MAX_VX_METERS_PER_SEC = 1.2;
    private static final double MAX_OMEGA_RAD_PER_SEC = 1.5;

    private final CommandSwerveDrivetrain drivetrain;
    private final ClimbVisionSubsystem climbVision;
    private final double targetDistanceMeters;

    private final PIDController distancePid = new PIDController(1.8, 0.0, 0.0);
    private final PIDController txPid = new PIDController(0.06, 0.0, 0.001);
    private final SwerveRequest.FieldCentric driveRequest =
        new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private int stableCycles = 0;

    public DriveToClimbDistanceCommand(
        CommandSwerveDrivetrain drivetrain,
        ClimbVisionSubsystem climbVision,
        double targetDistanceMeters
    ) {
        this.drivetrain = drivetrain;
        this.climbVision = climbVision;
        this.targetDistanceMeters = targetDistanceMeters;

        addRequirements(drivetrain, climbVision);
    }

    @Override
    public void initialize() {
        stableCycles = 0;
        distancePid.reset();
        txPid.reset();

        boolean isBlue = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue;
        int selectedPipeline = isBlue
            ? Constants.Vision.Climb.BLUE_PIPELINE_INDEX
            : Constants.Vision.Climb.RED_PIPELINE_INDEX;
        climbVision.setPipelineIndex(selectedPipeline);

        SmartDashboard.putString("ClimbDrive/State", "DrivingToDistance");
        SmartDashboard.putNumber("ClimbDrive/TargetDistanceMeters", targetDistanceMeters);
        SmartDashboard.putNumber("ClimbDrive/SelectedPipeline", selectedPipeline);
    }

    @Override
    public void execute() {
        if (!climbVision.hasTarget()) {
            stableCycles = 0;
            drivetrain.stop();
            SmartDashboard.putString("ClimbDrive/State", "NoTarget");
            return;
        }

        double distanceMeters = climbVision.getDistanceToTargetMeters();
        if (!Double.isFinite(distanceMeters) || distanceMeters <= 0.0) {
            stableCycles = 0;
            drivetrain.stop();
            SmartDashboard.putString("ClimbDrive/State", "InvalidDistance");
            return;
        }

        double txErrorDeg = climbVision.getTxDegrees();
        double distanceErrorMeters = distanceMeters - targetDistanceMeters;

        // Positive vx should move robot forward toward a farther target.
        double vx = MathUtil.clamp(
            -distancePid.calculate(distanceMeters, targetDistanceMeters),
            -MAX_VX_METERS_PER_SEC,
            MAX_VX_METERS_PER_SEC
        );

        double omega = MathUtil.clamp(
            txPid.calculate(txErrorDeg, 0.0),
            -MAX_OMEGA_RAD_PER_SEC,
            MAX_OMEGA_RAD_PER_SEC
        );

        drivetrain.setControl(
            driveRequest
                .withVelocityX(vx)
                .withVelocityY(0.0)
                .withRotationalRate(omega)
        );

        SmartDashboard.putString("ClimbDrive/State", "DrivingToDistance");
        SmartDashboard.putNumber("ClimbDrive/DistanceMeters", distanceMeters);
        SmartDashboard.putNumber("ClimbDrive/DistanceErrorMeters", distanceErrorMeters);
        SmartDashboard.putNumber("ClimbDrive/TxErrorDeg", txErrorDeg);
        SmartDashboard.putNumber("ClimbDrive/VxCmd", vx);
        SmartDashboard.putNumber("ClimbDrive/OmegaCmd", omega);

        if (Math.abs(distanceErrorMeters) <= DISTANCE_TOLERANCE_METERS
            && Math.abs(txErrorDeg) <= TX_TOLERANCE_DEG) {
            stableCycles++;
        } else {
            stableCycles = 0;
        }
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
        SmartDashboard.putString("ClimbDrive/State", interrupted ? "Interrupted" : "Complete");
    }

    @Override
    public boolean isFinished() {
        return stableCycles >= REQUIRED_STABLE_CYCLES;
    }
}
