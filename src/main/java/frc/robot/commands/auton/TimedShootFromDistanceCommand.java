package frc.robot.commands.auton;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class TimedShootFromDistanceCommand extends Command {

    private final ShooterFlywheelSubsystem shooter;
    private final ConveyorSubsystem conveyor;
    private final DoubleSupplier distanceMetersSupplier;
    private final double conveyorPercent;
    private final double durationSec;
    private final Timer timer = new Timer();

    public TimedShootFromDistanceCommand(
        ShooterFlywheelSubsystem shooter,
        ConveyorSubsystem conveyor,
        DoubleSupplier distanceMetersSupplier,
        double conveyorPercent,
        double durationSec
    ) {
        this.shooter = shooter;
        this.conveyor = conveyor;
        this.distanceMetersSupplier = distanceMetersSupplier;
        this.conveyorPercent = MathUtil.clamp(conveyorPercent, -1.0, 1.0);
        this.durationSec = Math.max(0.0, durationSec);

        addRequirements(shooter, conveyor);
    }

    @Override
    public void initialize() {
        timer.restart();
        conveyor.stop();
        SmartDashboard.putString("AutoShoot/State", "TimedSpinUp");
    }

    @Override
    public void execute() {
        double distanceMeters = distanceMetersSupplier.getAsDouble();
        shooter.setTargetFromDistanceMeters(distanceMeters);
        SmartDashboard.putNumber("AutoShoot/HubDistanceMeters", distanceMeters);

        boolean pauseDuringBoost = SmartDashboard.getBoolean(
            Constants.ShooterTune.PAUSE_FEED_WHEN_BOOST_KEY,
            Constants.ShooterTune.PAUSE_FEED_WHEN_BOOST_DEFAULT
        );
        boolean canFeed = shooter.atSpeed() && (!pauseDuringBoost || !shooter.isUsingBoost());

        if (canFeed) {
            conveyor.run(conveyorPercent);
            SmartDashboard.putString("AutoShoot/State", "TimedFeeding");
        } else {
            conveyor.stop();
            SmartDashboard.putString("AutoShoot/State", shooter.isUsingBoost() ? "TimedBoosting" : "TimedSpinUp");
        }

        SmartDashboard.putNumber("AutoShoot/DurationSec", durationSec);
        SmartDashboard.putNumber("AutoShoot/ElapsedSec", timer.get());
        SmartDashboard.putNumber("AutoShoot/RemainingSec", Math.max(0.0, durationSec - timer.get()));
    }

    @Override
    public void end(boolean interrupted) {
        timer.stop();
        conveyor.stop();
        shooter.stop();
        SmartDashboard.putString("AutoShoot/State", interrupted ? "TimedInterrupted" : "TimedComplete");
    }

    @Override
    public boolean isFinished() {
        return timer.hasElapsed(durationSec);
    }
}
