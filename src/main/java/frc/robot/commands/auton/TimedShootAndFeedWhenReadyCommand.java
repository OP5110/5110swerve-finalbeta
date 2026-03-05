package frc.robot.commands.auton;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class TimedShootAndFeedWhenReadyCommand extends Command {

    private final ShooterFlywheelSubsystem shooter;
    private final ConveyorSubsystem conveyor;
    private final DoubleSupplier rpmSupplier;
    private final double durationSec;
    private final Timer timer = new Timer();

    public TimedShootAndFeedWhenReadyCommand(
        ShooterFlywheelSubsystem shooter,
        ConveyorSubsystem conveyor,
        DoubleSupplier rpmSupplier,
        double durationSec
    ) {
        this.shooter = shooter;
        this.conveyor = conveyor;
        this.rpmSupplier = rpmSupplier;
        this.durationSec = Math.max(0.0, durationSec);

        addRequirements(shooter, conveyor);
    }

    @Override
    public void initialize() {
        timer.restart();
        conveyor.stop();
        SmartDashboard.putString("Shooter/FeedState", "TimedSpinningUp");
        SmartDashboard.putString("AutoShoot/State", "TimedSpinningUp");
        SmartDashboard.putNumber("AutoShoot/DurationSec", durationSec);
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

        boolean atSpeed = shooter.atSpeed();
        boolean usingBoost = shooter.isUsingBoost();
        boolean canFeed = atSpeed && (!pauseDuringBoost || !usingBoost);

        String feedState;
        if (canFeed) {
            conveyor.run(feedPower);
            feedState = "TimedFeeding";
        } else {
            conveyor.run(holdPower);
            if (usingBoost) {
                feedState = "TimedBoosting";
            } else if (atSpeed) {
                feedState = "TimedReadyHolding";
            } else {
                feedState = "TimedSpinningUp";
            }
        }

        SmartDashboard.putString("Shooter/FeedState", feedState);
        SmartDashboard.putString("AutoShoot/State", feedState);
        SmartDashboard.putNumber("AutoShoot/ElapsedSec", timer.get());
        SmartDashboard.putNumber("AutoShoot/RemainingSec", Math.max(0.0, durationSec - timer.get()));
    }

    @Override
    public void end(boolean interrupted) {
        timer.stop();
        conveyor.stop();
        shooter.stop();
        SmartDashboard.putString("Shooter/FeedState", "Idle");
        SmartDashboard.putString("AutoShoot/State", interrupted ? "TimedInterrupted" : "TimedComplete");
    }

    @Override
    public boolean isFinished() {
        return timer.hasElapsed(durationSec);
    }
}
