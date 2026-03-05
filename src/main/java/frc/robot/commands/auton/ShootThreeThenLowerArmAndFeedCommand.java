package frc.robot.commands.auton;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakeArmSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class ShootThreeThenLowerArmAndFeedCommand extends Command {

    private static final String FIRST_FUEL_COUNT_KEY = "Shooter/Seq/FirstFuelCount";
    private static final String CONVEYOR_ROTATIONS_PER_FUEL_KEY = "Shooter/Seq/ConveyorRotPerFuel";
    private static final String ARM_DOWN_SETPOINT_ROT_KEY = "Shooter/Seq/ArmDownSetpointRot";
    private static final String ARM_TOLERANCE_ROT_KEY = "Shooter/Seq/ArmToleranceRot";

    private static final double FIRST_FUEL_COUNT_DEFAULT = 3.0;
    private static final double CONVEYOR_ROTATIONS_PER_FUEL_DEFAULT = 1.0;
    private static final double ARM_DOWN_SETPOINT_ROT_DEFAULT =
        Constants.RobotContainer.INTAKE_ARM_BOTTOM_POSITION_DEG / 360.0;
    private static final double ARM_TOLERANCE_ROT_DEFAULT = 0.02;

    private enum Stage {
        SHOOT_FIRST_THREE,
        LOWER_ARM,
        FEED_MORE
    }

    private final ShooterFlywheelSubsystem shooter;
    private final ConveyorSubsystem conveyor;
    private final IntakeArmSubsystem intakeArm;
    private final DoubleSupplier rpmSupplier;

    private Stage stage = Stage.SHOOT_FIRST_THREE;
    private double fedConveyorRotations = 0.0;
    private double lastConveyorPositionRot = 0.0;
    private String feedState = "Idle";

    public ShootThreeThenLowerArmAndFeedCommand(
        ShooterFlywheelSubsystem shooter,
        ConveyorSubsystem conveyor,
        IntakeArmSubsystem intakeArm,
        DoubleSupplier rpmSupplier
    ) {
        this.shooter = shooter;
        this.conveyor = conveyor;
        this.intakeArm = intakeArm;
        this.rpmSupplier = rpmSupplier;

        addRequirements(shooter, conveyor, intakeArm);
        publishDashboardDefaults();
    }

    @Override
    public void initialize() {
        stage = Stage.SHOOT_FIRST_THREE;
        fedConveyorRotations = 0.0;
        lastConveyorPositionRot = conveyor.getPositionRotations();

        conveyor.stop();
        feedState = "Seq_SpinningUpFirstThree";
        SmartDashboard.putString("Shooter/FeedState", feedState);
        SmartDashboard.putString("AutoShoot/State", feedState);
        SmartDashboard.putString("Shooter/Seq/Stage", stage.name());
        SmartDashboard.putNumber("Shooter/Seq/FedConveyorRot", fedConveyorRotations);
    }

    @Override
    public void execute() {
        shooter.setTargetRPM(rpmSupplier.getAsDouble());

        double feedPower = MathUtil.clamp(
            SmartDashboard.getNumber(
                Constants.ShooterTune.CONVEYOR_FEED_POWER_KEY,
                Constants.ShooterTune.CONVEYOR_FEED_POWER_DEFAULT
            ),
            -1.0,
            1.0
        );
        double holdPower = MathUtil.clamp(
            SmartDashboard.getNumber(
                Constants.ShooterTune.CONVEYOR_HOLD_POWER_KEY,
                Constants.ShooterTune.CONVEYOR_HOLD_POWER_DEFAULT
            ),
            -1.0,
            1.0
        );
        boolean pauseDuringBoost = SmartDashboard.getBoolean(
            Constants.ShooterTune.PAUSE_FEED_WHEN_BOOST_KEY,
            Constants.ShooterTune.PAUSE_FEED_WHEN_BOOST_DEFAULT
        );

        int firstFuelCount = Math.max(0, (int) Math.round(SmartDashboard.getNumber(
            FIRST_FUEL_COUNT_KEY,
            FIRST_FUEL_COUNT_DEFAULT
        )));
        double rotationsPerFuel = Math.max(1e-4, SmartDashboard.getNumber(
            CONVEYOR_ROTATIONS_PER_FUEL_KEY,
            CONVEYOR_ROTATIONS_PER_FUEL_DEFAULT
        ));
        double requiredFirstStageRotations = firstFuelCount * rotationsPerFuel;
        double armDownSetpointRot = SmartDashboard.getNumber(
            ARM_DOWN_SETPOINT_ROT_KEY,
            ARM_DOWN_SETPOINT_ROT_DEFAULT
        );
        double armToleranceRot = Math.max(0.0, SmartDashboard.getNumber(
            ARM_TOLERANCE_ROT_KEY,
            ARM_TOLERANCE_ROT_DEFAULT
        ));

        boolean atSpeed = shooter.atSpeed();
        boolean usingBoost = shooter.isUsingBoost();
        boolean canFeed = atSpeed && (!pauseDuringBoost || !usingBoost);
        boolean feedingThisCycle = false;

        if (stage == Stage.SHOOT_FIRST_THREE && firstFuelCount == 0) {
            stage = Stage.LOWER_ARM;
        }

        switch (stage) {
            case SHOOT_FIRST_THREE:
                if (canFeed) {
                    conveyor.run(feedPower);
                    feedingThisCycle = true;
                    feedState = "Seq_FeedingFirstThree";
                } else {
                    conveyor.run(holdPower);
                    feedState = usingBoost ? "Seq_BoostingFirstThree" : "Seq_SpinningUpFirstThree";
                }

                if (fedConveyorRotations >= requiredFirstStageRotations) {
                    stage = Stage.LOWER_ARM;
                    conveyor.run(holdPower);
                    feedState = "Seq_LoweringArm";
                }
                break;

            case LOWER_ARM:
                intakeArm.setPosition(armDownSetpointRot);
                conveyor.run(holdPower);
                feedState = "Seq_LoweringArm";

                if (Math.abs(intakeArm.getPosition() - armDownSetpointRot) <= armToleranceRot) {
                    stage = Stage.FEED_MORE;
                    feedState = "Seq_FeedingAfterLower";
                }
                break;

            case FEED_MORE:
                intakeArm.setPosition(armDownSetpointRot);
                if (canFeed) {
                    conveyor.run(feedPower);
                    feedingThisCycle = true;
                    feedState = "Seq_FeedingAfterLower";
                } else {
                    conveyor.run(holdPower);
                    feedState = usingBoost ? "Seq_BoostingAfterLower" : "Seq_ReadyHoldingAfterLower";
                }
                break;
        }

        double currentConveyorPositionRot = conveyor.getPositionRotations();
        if (feedingThisCycle) {
            fedConveyorRotations += Math.abs(currentConveyorPositionRot - lastConveyorPositionRot);
        }
        lastConveyorPositionRot = currentConveyorPositionRot;

        SmartDashboard.putString("Shooter/FeedState", feedState);
        SmartDashboard.putString("AutoShoot/State", feedState);
        SmartDashboard.putString("Shooter/Seq/Stage", stage.name());
        SmartDashboard.putNumber("Shooter/Seq/FedConveyorRot", fedConveyorRotations);
    }

    @Override
    public void end(boolean interrupted) {
        conveyor.stop();
        shooter.stop();
        SmartDashboard.putString("Shooter/FeedState", "Idle");
        SmartDashboard.putString("AutoShoot/State", interrupted ? "Interrupted" : "Idle");
        SmartDashboard.putString("Shooter/Seq/Stage", "Idle");
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    private void publishDashboardDefaults() {
        SmartDashboard.setDefaultNumber(FIRST_FUEL_COUNT_KEY, FIRST_FUEL_COUNT_DEFAULT);
        SmartDashboard.setDefaultNumber(
            CONVEYOR_ROTATIONS_PER_FUEL_KEY,
            CONVEYOR_ROTATIONS_PER_FUEL_DEFAULT
        );
        SmartDashboard.setDefaultNumber(ARM_DOWN_SETPOINT_ROT_KEY, ARM_DOWN_SETPOINT_ROT_DEFAULT);
        SmartDashboard.setDefaultNumber(ARM_TOLERANCE_ROT_KEY, ARM_TOLERANCE_ROT_DEFAULT);
    }
}
