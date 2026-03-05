package frc.robot.commands.auton;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ClimberSubsystem;

public class AutoClimberSequenceCommand extends Command {

    private enum Stage {
        UNLOCK,
        RAISE,
        WAIT,
        PULL_DOWN,
        RELOCK,
        DONE
    }

    private final ClimberSubsystem climber;
    private final Timer timer = new Timer();

    private Stage stage = Stage.UNLOCK;

    private double unlockSec;
    private double raiseSec;
    private double waitSec;
    private double pullDownSec;
    private double relockSec;
    private double raisePercent;
    private double pullDownPercent;

    private double unlockEndSec;
    private double raiseEndSec;
    private double waitEndSec;
    private double pullDownEndSec;
    private double relockEndSec;

    public AutoClimberSequenceCommand(ClimberSubsystem climber) {
        this.climber = climber;
        addRequirements(climber);
        publishDashboardDefaults();
    }

    @Override
    public void initialize() {
        loadTuning();
        computeTimeline();

        timer.restart();
        stage = Stage.UNLOCK;

        climber.disengageLatch();
        climber.stopMotor();

        publishPlannedTimestamps();
        publishState("Running");
    }

    @Override
    public void execute() {
        double elapsedSec = timer.get();

        switch (stage) {
            case UNLOCK:
                climber.disengageLatch();
                climber.stopMotor();
                if (elapsedSec >= unlockEndSec) {
                    stage = Stage.RAISE;
                }
                break;

            case RAISE:
                driveClimber(raisePercent);
                if (elapsedSec >= raiseEndSec) {
                    climber.stopMotor();
                    stage = Stage.WAIT;
                }
                break;

            case WAIT:
                climber.stopMotor();
                if (elapsedSec >= waitEndSec) {
                    stage = Stage.PULL_DOWN;
                }
                break;

            case PULL_DOWN:
                driveClimber(-pullDownPercent);
                if (elapsedSec >= pullDownEndSec) {
                    climber.stopMotor();
                    climber.engageLatch();
                    stage = Stage.RELOCK;
                }
                break;

            case RELOCK:
                climber.stopMotor();
                climber.engageLatch();
                if (elapsedSec >= relockEndSec) {
                    stage = Stage.DONE;
                }
                break;

            case DONE:
                climber.stopAndHold();
                break;
        }

        publishState("Running");
    }

    @Override
    public void end(boolean interrupted) {
        timer.stop();
        climber.stopAndHold();
        publishState(interrupted ? "Interrupted" : "Complete");
    }

    @Override
    public boolean isFinished() {
        return stage == Stage.DONE && timer.hasElapsed(relockEndSec);
    }

    private void publishDashboardDefaults() {
        SmartDashboard.setDefaultNumber(
            Constants.Climber.AUTO_UNLOCK_SEC_KEY,
            Constants.Climber.AUTO_UNLOCK_SEC_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.Climber.AUTO_RAISE_SEC_KEY,
            Constants.Climber.AUTO_RAISE_SEC_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.Climber.AUTO_WAIT_SEC_KEY,
            Constants.Climber.AUTO_WAIT_SEC_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.Climber.AUTO_PULL_DOWN_SEC_KEY,
            Constants.Climber.AUTO_PULL_DOWN_SEC_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.Climber.AUTO_RELOCK_SEC_KEY,
            Constants.Climber.AUTO_RELOCK_SEC_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.Climber.AUTO_RAISE_PERCENT_KEY,
            Constants.Climber.AUTO_RAISE_PERCENT_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.Climber.AUTO_PULL_DOWN_PERCENT_KEY,
            Constants.Climber.AUTO_PULL_DOWN_PERCENT_DEFAULT
        );
    }

    private void loadTuning() {
        unlockSec = Math.max(0.0, SmartDashboard.getNumber(
            Constants.Climber.AUTO_UNLOCK_SEC_KEY,
            Constants.Climber.AUTO_UNLOCK_SEC_DEFAULT
        ));
        raiseSec = Math.max(0.0, SmartDashboard.getNumber(
            Constants.Climber.AUTO_RAISE_SEC_KEY,
            Constants.Climber.AUTO_RAISE_SEC_DEFAULT
        ));
        waitSec = Math.max(0.0, SmartDashboard.getNumber(
            Constants.Climber.AUTO_WAIT_SEC_KEY,
            Constants.Climber.AUTO_WAIT_SEC_DEFAULT
        ));
        pullDownSec = Math.max(0.0, SmartDashboard.getNumber(
            Constants.Climber.AUTO_PULL_DOWN_SEC_KEY,
            Constants.Climber.AUTO_PULL_DOWN_SEC_DEFAULT
        ));
        relockSec = Math.max(0.0, SmartDashboard.getNumber(
            Constants.Climber.AUTO_RELOCK_SEC_KEY,
            Constants.Climber.AUTO_RELOCK_SEC_DEFAULT
        ));

        raisePercent = Math.abs(MathUtil.clamp(SmartDashboard.getNumber(
            Constants.Climber.AUTO_RAISE_PERCENT_KEY,
            Constants.Climber.AUTO_RAISE_PERCENT_DEFAULT
        ), -1.0, 1.0));
        pullDownPercent = Math.abs(MathUtil.clamp(SmartDashboard.getNumber(
            Constants.Climber.AUTO_PULL_DOWN_PERCENT_KEY,
            Constants.Climber.AUTO_PULL_DOWN_PERCENT_DEFAULT
        ), -1.0, 1.0));
    }

    private void computeTimeline() {
        unlockEndSec = unlockSec;
        raiseEndSec = unlockEndSec + raiseSec;
        waitEndSec = raiseEndSec + waitSec;
        pullDownEndSec = waitEndSec + pullDownSec;
        relockEndSec = pullDownEndSec + relockSec;
    }

    private void publishPlannedTimestamps() {
        SmartDashboard.putNumber("Climber/Auto/TsUnlockStartSec", 0.0);
        SmartDashboard.putNumber("Climber/Auto/TsUnlockEndSec", unlockEndSec);
        SmartDashboard.putNumber("Climber/Auto/TsRaiseStartSec", unlockEndSec);
        SmartDashboard.putNumber("Climber/Auto/TsRaiseEndSec", raiseEndSec);
        SmartDashboard.putNumber("Climber/Auto/TsWaitStartSec", raiseEndSec);
        SmartDashboard.putNumber("Climber/Auto/TsWaitEndSec", waitEndSec);
        SmartDashboard.putNumber("Climber/Auto/TsPullDownStartSec", waitEndSec);
        SmartDashboard.putNumber("Climber/Auto/TsPullDownEndSec", pullDownEndSec);
        SmartDashboard.putNumber("Climber/Auto/TsRelockStartSec", pullDownEndSec);
        SmartDashboard.putNumber("Climber/Auto/TsRelockEndSec", relockEndSec);
        SmartDashboard.putNumber("Climber/Auto/TotalTimeSec", relockEndSec);
    }

    private void publishState(String status) {
        SmartDashboard.putString("Climber/Auto/Status", status);
        SmartDashboard.putString("Climber/Auto/Stage", stage.name());
        SmartDashboard.putNumber("Climber/Auto/ElapsedSec", timer.get());
        SmartDashboard.putNumber("Climber/Auto/RemainingSec", Math.max(0.0, relockEndSec - timer.get()));
    }

    private void driveClimber(double percent) {
        if (Math.abs(percent) < 0.01) {
            climber.stopMotor();
        } else {
            climber.run(percent);
        }
    }
}
