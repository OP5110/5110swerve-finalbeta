package frc.robot.subsystems;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ShooterFlywheelSubsystem extends SubsystemBase {

    private static final int FLYWHEEL_CAN_ID = Constants.CanIds.SHOOTER_FLYWHEEL;
    private static final boolean FLYWHEEL_INVERTED = true;

    // Safe operating bounds for a single Vortex shooter
    private static final double MIN_RPM = -6200.0;
    private static final double MAX_RPM = 6200.0;
    private static final double TARGET_CHANGE_RESET_RPM = 10.0;

    // Distance (m) to RPM table. Tune on-robot.
    private static final double[] DISTANCE_BREAKPOINTS_METERS = {
        1.0, 1.5, 2.0, 2.5, 3.0, 3.5
    };

    private static final double[] RPM_BREAKPOINTS = {
        2600, 3100, 3600, 4200, 4800, 5400
    };

    private final SparkFlex flywheelMotor;
    private final SparkClosedLoopController flywheelVelocityController;

    private double requestedTargetRPM = 0.0;
    private double activeTargetRPM = 0.0;
    private boolean controlEnabled = false;
    private boolean usingBoost = false;
    private double rpmSlope = 0.0;
    private double lastRPM = 0.0;
    private double lastTimestampSec = 0.0;
    private double atSpeedStartSec = Double.NaN;
    private boolean atSpeedReady = false;

    @SuppressWarnings("removal")
    public ShooterFlywheelSubsystem() {
        flywheelMotor = new SparkFlex(FLYWHEEL_CAN_ID, MotorType.kBrushless);

        SparkFlexConfig config = new SparkFlexConfig();
        config.idleMode(IdleMode.kCoast);
        config.smartCurrentLimit(40);
        config.inverted(FLYWHEEL_INVERTED);

        // Start-point tuning values for load disturbance rejection.
        config.closedLoop.p(0.00045);
        config.closedLoop.i(0.0);
        config.closedLoop.d(0.);
        config.closedLoop.velocityFF(0.00020);

        flywheelMotor.configure(
            config,
            SparkFlex.ResetMode.kResetSafeParameters,
            SparkFlex.PersistMode.kPersistParameters
        );

        flywheelVelocityController = flywheelMotor.getClosedLoopController();
        lastTimestampSec = Timer.getFPGATimestamp();
        lastRPM = getCurrentRPM();

        publishDashboardDefaults();
    }

    @SuppressWarnings("removal")
    public void setTargetRPM(double rpm) {
        double clampedRPM = MathUtil.clamp(rpm, MIN_RPM, MAX_RPM);

        if (Math.abs(clampedRPM) < 1e-3) {
            stop();
            return;
        }

        if (!controlEnabled || Math.abs(clampedRPM - requestedTargetRPM) > TARGET_CHANGE_RESET_RPM) {
            resetAtSpeedState();
        }

        requestedTargetRPM = clampedRPM;
        controlEnabled = true;
    }

    public void setTargetFromDistanceMeters(double distanceMeters) {
        setTargetRPM(getRecommendedRPMForDistanceMeters(distanceMeters));
    }

    public double getRecommendedRPMForDistanceMeters(double distanceMeters) {
        if (DISTANCE_BREAKPOINTS_METERS.length == 0 || RPM_BREAKPOINTS.length == 0) {
            return 0.0;
        }

        if (distanceMeters <= DISTANCE_BREAKPOINTS_METERS[0]) {
            return RPM_BREAKPOINTS[0];
        }

        int last = DISTANCE_BREAKPOINTS_METERS.length - 1;
        if (distanceMeters >= DISTANCE_BREAKPOINTS_METERS[last]) {
            return RPM_BREAKPOINTS[last];
        }

        for (int i = 1; i < DISTANCE_BREAKPOINTS_METERS.length; i++) {
            if (distanceMeters <= DISTANCE_BREAKPOINTS_METERS[i]) {
                double x0 = DISTANCE_BREAKPOINTS_METERS[i - 1];
                double x1 = DISTANCE_BREAKPOINTS_METERS[i];
                double y0 = RPM_BREAKPOINTS[i - 1];
                double y1 = RPM_BREAKPOINTS[i];

                double t = (distanceMeters - x0) / (x1 - x0);
                return y0 + t * (y1 - y0);
            }
        }

        return RPM_BREAKPOINTS[last];
    }

    public double getCurrentRPM() {
        return flywheelMotor.getEncoder().getVelocity();
    }

    public double getPositionRotations() {
        return flywheelMotor.getEncoder().getPosition();
    }

    public double getPositionDegrees() {
        return getPositionRotations() * 360.0;
    }

    public double getTargetRPM() {
        return activeTargetRPM;
    }

    public boolean atSpeed() {
        return atSpeedReady;
    }

    public boolean atSpeed(double toleranceRPM) {
        if (!controlEnabled) {
            return false;
        }

        // Keep overload for compatibility; primary ready-to-feed logic uses atSpeed().
        return getCurrentRPM() >= (activeTargetRPM - Math.abs(toleranceRPM));
    }

    public boolean isUsingBoost() {
        return controlEnabled && usingBoost;
    }

    public void stop() {
        controlEnabled = false;
        usingBoost = false;
        requestedTargetRPM = 0.0;
        activeTargetRPM = 0.0;
        resetAtSpeedState();
        flywheelMotor.set(0.0);
    }

    @Override
    @SuppressWarnings("removal")
    public void periodic() {
        double nowSec = Timer.getFPGATimestamp();
        double currentRPM = getCurrentRPM();
        double vbat = RobotController.getBatteryVoltage();

        updateSlope(nowSec, currentRPM);

        if (!controlEnabled) {
            activeTargetRPM = 0.0;
            usingBoost = false;
            resetAtSpeedState();
        } else {
            activeTargetRPM = getActiveTargetRPM();
            runControlLoop(currentRPM, vbat);
            updateAtSpeedState(nowSec, currentRPM);
        }

        SmartDashboard.putNumber("Shooter/TargetRPM", activeTargetRPM);
        SmartDashboard.putNumber("Shooter/CurrentRPM", currentRPM);
        SmartDashboard.putNumber("Shooter/ErrorRPM", activeTargetRPM - currentRPM);
        SmartDashboard.putNumber("Shooter/RPMSlope", rpmSlope);
        SmartDashboard.putBoolean("Shooter/UsingBoost", usingBoost);
        SmartDashboard.putNumber("Shooter/Vbat", vbat);
        SmartDashboard.putBoolean("Shooter/AtSpeed", atSpeedReady);
        SmartDashboard.putNumber("Aux/Shooter/PositionRot", getPositionRotations());
        SmartDashboard.putNumber("Aux/Shooter/PositionDeg", getPositionDegrees());
        SmartDashboard.putNumber("Aux/Shooter/SpeedRPM", currentRPM);
    }

    private void publishDashboardDefaults() {
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.AT_SPEED_TOL_RPM_KEY,
            Constants.ShooterTune.AT_SPEED_TOL_RPM_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.AT_SPEED_STABLE_SEC_KEY,
            Constants.ShooterTune.AT_SPEED_STABLE_SEC_DEFAULT
        );
        SmartDashboard.setDefaultBoolean(
            Constants.ShooterTune.BOOST_ENABLED_KEY,
            Constants.ShooterTune.BOOST_ENABLED_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.BOOST_VOLTS_REQUESTED_KEY,
            Constants.ShooterTune.BOOST_VOLTS_REQUESTED_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.HANDOFF_TIME_SEC_KEY,
            Constants.ShooterTune.HANDOFF_TIME_SEC_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.MIN_SLOPE_RPM_PER_SEC_KEY,
            Constants.ShooterTune.MIN_SLOPE_RPM_PER_SEC_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.V_BAT_HIGH_KEY,
            Constants.ShooterTune.V_BAT_HIGH_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.V_BAT_MID_KEY,
            Constants.ShooterTune.V_BAT_MID_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.V_BAT_LOW_KEY,
            Constants.ShooterTune.V_BAT_LOW_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.BOOST_MAX_AT_HIGH_V_KEY,
            Constants.ShooterTune.BOOST_MAX_AT_HIGH_V_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.BOOST_MAX_AT_MID_V_KEY,
            Constants.ShooterTune.BOOST_MAX_AT_MID_V_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.BOOST_MAX_AT_LOW_V_KEY,
            Constants.ShooterTune.BOOST_MAX_AT_LOW_V_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.BOOST_MAX_AT_VERY_LOW_V_KEY,
            Constants.ShooterTune.BOOST_MAX_AT_VERY_LOW_V_DEFAULT
        );
        SmartDashboard.setDefaultBoolean(
            Constants.ShooterTune.OVERRIDE_ENABLED_KEY,
            Constants.ShooterTune.OVERRIDE_ENABLED_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.OVERRIDE_RPM_KEY,
            Constants.ShooterTune.OVERRIDE_RPM_DEFAULT
        );
        SmartDashboard.setDefaultString("Shooter/FeedState", "Idle");
    }

    private double getActiveTargetRPM() {
        boolean overrideEnabled = SmartDashboard.getBoolean(
            Constants.ShooterTune.OVERRIDE_ENABLED_KEY,
            Constants.ShooterTune.OVERRIDE_ENABLED_DEFAULT
        );

        if (!overrideEnabled) {
            return requestedTargetRPM;
        }

        double overrideRPM = SmartDashboard.getNumber(
            Constants.ShooterTune.OVERRIDE_RPM_KEY,
            Constants.ShooterTune.OVERRIDE_RPM_DEFAULT
        );
        return MathUtil.clamp(overrideRPM, MIN_RPM, MAX_RPM);
    }

    @SuppressWarnings("removal")
    private void runControlLoop(double currentRPM, double vbat) {
        if (Math.abs(activeTargetRPM) < 1e-3) {
            usingBoost = false;
            flywheelMotor.set(0.0);
            return;
        }

        double errorRPM = activeTargetRPM - currentRPM;
        double minSlope = Math.abs(SmartDashboard.getNumber(
            Constants.ShooterTune.MIN_SLOPE_RPM_PER_SEC_KEY,
            Constants.ShooterTune.MIN_SLOPE_RPM_PER_SEC_DEFAULT
        ));
        double effectiveSlope = Math.max(Math.abs(rpmSlope), minSlope);
        double etaSec = Math.max(0.0, errorRPM) / effectiveSlope;
        double handoffTimeSec = Math.max(0.0, SmartDashboard.getNumber(
            Constants.ShooterTune.HANDOFF_TIME_SEC_KEY,
            Constants.ShooterTune.HANDOFF_TIME_SEC_DEFAULT
        ));
        boolean boostEnabled = SmartDashboard.getBoolean(
            Constants.ShooterTune.BOOST_ENABLED_KEY,
            Constants.ShooterTune.BOOST_ENABLED_DEFAULT
        );

        usingBoost = boostEnabled && errorRPM > 0.0 && etaSec > handoffTimeSec;

        if (usingBoost) {
            double requestedBoostVolts = Math.abs(SmartDashboard.getNumber(
                Constants.ShooterTune.BOOST_VOLTS_REQUESTED_KEY,
                Constants.ShooterTune.BOOST_VOLTS_REQUESTED_DEFAULT
            ));
            double maxBoostFromBattery = getBatteryAwareBoostCapVolts(vbat);
            double appliedBoostVolts = Math.min(requestedBoostVolts, maxBoostFromBattery);
            appliedBoostVolts = Math.min(appliedBoostVolts, Math.max(0.0, vbat));
            flywheelMotor.setVoltage(Math.copySign(appliedBoostVolts, activeTargetRPM));
        } else {
            flywheelVelocityController.setReference(
                activeTargetRPM,
                SparkFlex.ControlType.kVelocity
            );
        }
    }

    private double getBatteryAwareBoostCapVolts(double vbat) {
        double vbatHigh = SmartDashboard.getNumber(
            Constants.ShooterTune.V_BAT_HIGH_KEY,
            Constants.ShooterTune.V_BAT_HIGH_DEFAULT
        );
        double vbatMid = SmartDashboard.getNumber(
            Constants.ShooterTune.V_BAT_MID_KEY,
            Constants.ShooterTune.V_BAT_MID_DEFAULT
        );
        double vbatLow = SmartDashboard.getNumber(
            Constants.ShooterTune.V_BAT_LOW_KEY,
            Constants.ShooterTune.V_BAT_LOW_DEFAULT
        );

        if (vbat >= vbatHigh) {
            return Math.max(0.0, SmartDashboard.getNumber(
                Constants.ShooterTune.BOOST_MAX_AT_HIGH_V_KEY,
                Constants.ShooterTune.BOOST_MAX_AT_HIGH_V_DEFAULT
            ));
        }

        if (vbat >= vbatMid) {
            return Math.max(0.0, SmartDashboard.getNumber(
                Constants.ShooterTune.BOOST_MAX_AT_MID_V_KEY,
                Constants.ShooterTune.BOOST_MAX_AT_MID_V_DEFAULT
            ));
        }

        if (vbat >= vbatLow) {
            return Math.max(0.0, SmartDashboard.getNumber(
                Constants.ShooterTune.BOOST_MAX_AT_LOW_V_KEY,
                Constants.ShooterTune.BOOST_MAX_AT_LOW_V_DEFAULT
            ));
        }

        return Math.max(0.0, SmartDashboard.getNumber(
            Constants.ShooterTune.BOOST_MAX_AT_VERY_LOW_V_KEY,
            Constants.ShooterTune.BOOST_MAX_AT_VERY_LOW_V_DEFAULT
        ));
    }

    private void updateSlope(double nowSec, double currentRPM) {
        double dtSec = nowSec - lastTimestampSec;
        if (dtSec > 1e-4) {
            rpmSlope = (currentRPM - lastRPM) / dtSec;
        } else {
            rpmSlope = 0.0;
        }
        lastTimestampSec = nowSec;
        lastRPM = currentRPM;
    }

    private void updateAtSpeedState(double nowSec, double currentRPM) {
        if (!controlEnabled || Math.abs(activeTargetRPM) < 1e-3) {
            resetAtSpeedState();
            return;
        }

        double toleranceRPM = Math.abs(SmartDashboard.getNumber(
            Constants.ShooterTune.AT_SPEED_TOL_RPM_KEY,
            Constants.ShooterTune.AT_SPEED_TOL_RPM_DEFAULT
        ));
        double stableSec = Math.max(0.0, SmartDashboard.getNumber(
            Constants.ShooterTune.AT_SPEED_STABLE_SEC_KEY,
            Constants.ShooterTune.AT_SPEED_STABLE_SEC_DEFAULT
        ));
        double readyThresholdRPM = activeTargetRPM - toleranceRPM;

        if (currentRPM >= readyThresholdRPM) {
            if (Double.isNaN(atSpeedStartSec)) {
                atSpeedStartSec = nowSec;
            }
            atSpeedReady = (nowSec - atSpeedStartSec) >= stableSec;
        } else {
            resetAtSpeedState();
        }
    }

    private void resetAtSpeedState() {
        atSpeedStartSec = Double.NaN;
        atSpeedReady = false;
    }
}
