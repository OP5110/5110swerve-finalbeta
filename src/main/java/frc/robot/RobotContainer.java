package frc.robot;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.commands.auton.AutoClimberSequenceCommand;
import frc.robot.commands.AlignToClimbPostCommand;
import frc.robot.commands.AlignToFuelHubCommand;
import frc.robot.commands.DriveToClimbDistanceCommand;
import frc.robot.commands.auton.RunConveyorForwardAutoCommand;
import frc.robot.commands.auton.RunConveyorReverseAutoCommand;
import frc.robot.commands.auton.RunIntakeForwardAutoCommand;
import frc.robot.commands.auton.RunIntakeReverseAutoCommand;
import frc.robot.commands.ShootAndFeedWhenReady;
import frc.robot.commands.auton.ShootFeedNoAlignCommand;
import frc.robot.commands.auton.ShootThreeThenLowerArmAndFeedCommand;
import frc.robot.commands.auton.TimedShootAndFeedWhenReadyCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.BlinkinLedSubsystem;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.ClimbVisionSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakeArmSubsystem;
import frc.robot.subsystems.IntakeRollerSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class RobotContainer {

    /* ================= CONTROLLER ================= */
    private final CommandXboxController driverController =
            new CommandXboxController(0);
    private final CommandXboxController auxController =
            new CommandXboxController(1);

    /* ================= DRIVETRAIN ================= */
    public final CommandSwerveDrivetrain drivetrain =
            TunerConstants.createDrivetrain();
    private final IntakeArmSubsystem intakeArm =
            new IntakeArmSubsystem();
    private final IntakeRollerSubsystem intakeRoller =
            new IntakeRollerSubsystem();
    private final ShooterFlywheelSubsystem shooterFlywheel =
            new ShooterFlywheelSubsystem();
    private final ConveyorSubsystem conveyor =
            new ConveyorSubsystem();
    private final ClimberSubsystem climber =
            new ClimberSubsystem();
    private final ClimbVisionSubsystem climbVision =
            new ClimbVisionSubsystem();
    private final BlinkinLedSubsystem ledSubsystem =
            new BlinkinLedSubsystem();
    private final Telemetry telemetry =
            new Telemetry(Constants.RobotContainer.MAX_SPEED);

    /* ================= DRIVE REQUEST ================= */
    private final SwerveRequest.FieldCentric driveRequest =
            new SwerveRequest.FieldCentric()
                    .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    /* ================= HEADING CONTROL ================= */
    private final PIDController headingPID =
            new PIDController(5.0, 0.0, 0.1);

    private boolean orbitMode = false;
    private boolean headingHoldEnabled = true;
    private boolean headingTargetInitialized = false;
    private double headingStickMagnitude = 0.0;
    private double snapTarget = 0.0;

    public RobotContainer() {

        headingPID.enableContinuousInput(-Math.PI, Math.PI);

        registerPathPlannerNamedCommands();
        publishShooterCommandDashboardDefaults();
        configureBindings();
    }

    private void configureBindings() {
        /* ================= INTAKE ARM DEFAULT MANUAL (AUX RIGHT STICK Y) ================= */
        intakeArm.setDefaultCommand(
                intakeArm.run(() -> {
                    double manualPercent = applyDeadband(-auxController.getRightY())
                            * Constants.RobotContainer.INTAKE_ARM_MANUAL_SCALE;

                    if (Math.abs(manualPercent) > 0.0) {
                        intakeArm.manualMove(manualPercent);
                    } else {
                        intakeArm.setPosition(intakeArm.getPosition());
                    }
                })
        );

        /* ================= DEFAULT DRIVE ================= */
        drivetrain.setDefaultCommand(
                drivetrain.run(() -> {

                    double vx = applyDeadband(driverController.getLeftY())
                            * Constants.RobotContainer.DRIVER_TRANSLATION_INVERT
                            * Constants.RobotContainer.MAX_SPEED;
                    double vy = applyDeadband(driverController.getLeftX())
                            * Constants.RobotContainer.DRIVER_TRANSLATION_INVERT
                            * Constants.RobotContainer.MAX_SPEED;

                    if (!headingTargetInitialized) {
                        snapTarget = MathUtil.angleModulus(
                                drivetrain.getPose().getRotation().getRadians());
                        headingTargetInitialized = true;
                        headingHoldEnabled = true;
                        headingPID.reset();
                    }

                    double omega;

                    if (orbitMode) {
                        headingStickMagnitude = 0.0;
                        omega = calculateOrbitOmega();
                    }
                    else {
                        double hx = applyDeadband(driverController.getRightX())
                                * Constants.RobotContainer.HEADING_STICK_X_INVERT;
                        double hy = applyDeadband(driverController.getRightY())
                                * Constants.RobotContainer.HEADING_STICK_Y_INVERT;
                        headingStickMagnitude = Math.hypot(hx, hy);

                        if (headingStickMagnitude >= Constants.RobotContainer.HEADING_STICK_ACTIVATE_RADIUS) {
                            snapTarget = MathUtil.angleModulus(Math.atan2(hx, hy));
                            headingHoldEnabled = true;
                        }

                        omega = headingHoldEnabled ? calculateHeadingHoldOmega() : 0.0;
                    }

                    drivetrain.setControl(
                            driveRequest
                                    .withVelocityX(vx)
                                    .withVelocityY(vy)
                                    .withRotationalRate(omega)
                    );

                    double currentHeading = drivetrain.getPose().getRotation().getRadians();
                    double headingError = MathUtil.angleModulus(snapTarget - currentHeading);
                    SmartDashboard.putNumber("Drive/HeadingTargetDeg", Math.toDegrees(snapTarget));
                    SmartDashboard.putNumber("Drive/HeadingCurrentDeg", Math.toDegrees(currentHeading));
                    SmartDashboard.putNumber("Drive/HeadingErrorDeg", Math.toDegrees(headingError));
                    SmartDashboard.putNumber("Drive/HeadingStickMag", headingStickMagnitude);
                    SmartDashboard.putBoolean("Drive/HeadingHoldEnabled", headingHoldEnabled);
                })
        );

        /* ================= FIELD ORIENT RESET (Press A) ================= */
        driverController.a().onTrue(
                Commands.runOnce(() -> {
                    drivetrain.seedFieldCentric();
                    snapTarget = MathUtil.angleModulus(
                            drivetrain.getPose().getRotation().getRadians());
                    headingHoldEnabled = true;
                    headingTargetInitialized = true;
                    orbitMode = false;
                    headingPID.reset();
                }, drivetrain)
        );

        /* ================= ORBIT (Hold B) ================= */
        driverController.b().whileTrue(
                Commands.startEnd(
                        () -> {
                            orbitMode = true;
                            headingPID.reset();
                        },
                        () -> orbitMode = false
                )
        );

        /* ================= SNAP (POV UP/DOWN) ================= */
        driverController.povUp().onTrue(Commands.runOnce(() -> setSnap(0)));
        driverController.povDown().onTrue(Commands.runOnce(() -> setSnap(180)));

        /* ================= CLIMBER LATCH MANUAL (DRIVER POV RIGHT/LEFT) ================= */
        driverController.povRight().onTrue(
                Commands.runOnce(climber::nudgeLatchDown, climber)
        );
        driverController.povLeft().onTrue(
                Commands.runOnce(climber::nudgeLatchUp, climber)
        );

        /* ================= MANUAL SQUARE TO HUB (Hold X) ================= */
        driverController.x().whileTrue(
                new AlignToFuelHubCommand(drivetrain).repeatedly()
        );

        /* ================= CLIMB POST ALIGN (Hold Y) ================= */
        driverController.y().whileTrue(
                new AlignToClimbPostCommand(drivetrain, climbVision, ledSubsystem).repeatedly()
        );

        /* ================= CLIMBER DRIVE CONTROL (DRIVER RT/LT) ================= */
        driverController.rightTrigger(Constants.RobotContainer.TRIGGER_DEADBAND)
                .or(driverController.leftTrigger(Constants.RobotContainer.TRIGGER_DEADBAND))
                .whileTrue(
                        Commands.runEnd(
                                () -> climber.run(getDriverClimberPercent()),
                                climber::stopAndHold,
                                climber
                        )
                );

        /* ================= CLIMBER LATCH (DRIVER BUMPERS) ================= */
        driverController.leftBumper().onTrue(
                Commands.runOnce(climber::disengageLatch, climber)
        );
        driverController.rightBumper().onTrue(
                Commands.runOnce(climber::engageLatch, climber)
        );

        /* ================= FIXED RPM INTAKE (AUX TRIGGERS) ================= */
        auxController.rightTrigger(Constants.RobotContainer.TRIGGER_DEADBAND).whileTrue(
                Commands.startEnd(
                        () -> intakeRoller.setTargetRPM(5000.0),
                        intakeRoller::stop,
                        intakeRoller
                )
        );

        auxController.leftTrigger(Constants.RobotContainer.TRIGGER_DEADBAND).whileTrue(
                Commands.startEnd(
                        () -> intakeRoller.setTargetRPM(-3000.0),
                        intakeRoller::stop,
                        intakeRoller
                )
        );

        /* ================= MANUAL SHOOT/FEED (AUX BUMPERS) ================= */
        // Old coordinated shoot/feed command kept for reference:
        // auxController.rightBumper().whileTrue(
        //         new ShootAndFeedWhenReady(
        //                 shooterFlywheel,
        //                 conveyor,
        //                 this::getShootCommandRPM
        //         )
        // );

        auxController.rightBumper().whileTrue(
                new ShootFeedNoAlignCommand(
                        shooterFlywheel,
                        conveyor,
                        this::getShootCommandRPM
                )
        );

        auxController.leftBumper().whileTrue(
                Commands.startEnd(
                        () -> conveyor.run(Constants.RobotContainer.SHOOT_CONVEYOR_PERCENT),
                        conveyor::stop,
                        conveyor
                )
        );


        /* ================= INTAKE ARM PRESETS (AUX X/Y) ================= */
        auxController.y().onTrue(
                Commands.runOnce(
                        () -> intakeArm.setPosition(
                                Constants.RobotContainer.INTAKE_ARM_TOP_POSITION_DEG / 360.0),
                        intakeArm
                )
        );

        auxController.x().onTrue(
                Commands.runOnce(
                        () -> intakeArm.setPosition(
                                Constants.RobotContainer.INTAKE_ARM_BOTTOM_POSITION_DEG / 360.0),
                        intakeArm
                )
        );

        /* ================= CLIMB DISTANCE DRIVE (AUX OPTIONS) ================= */
        auxController.start().onTrue(
                new DriveToClimbDistanceCommand(
                        drivetrain,
                        climbVision,
                        Constants.Vision.Climb.TARGET_DISTANCE_METERS
                )
        );

        // Old trigger shooter bindings (commented out so triggers can control intake):
        // auxController.leftTrigger(0.25).whileTrue(
        //         Commands.sequence(
        //                 new AlignToFuelHubCommand(drivetrain)
        //                         .withTimeout(FUEL_HUB_ALIGN_TIMEOUT_SEC),
        //                 new ShootFromDistanceCommand(
        //                         shooterFlywheel,
        //                         conveyor,
        //                         this::getDistanceToFuelHubMeters,
        //                         SHOOT_CONVEYOR_PERCENT
        //                 )
        //         )
        // );
        //
        // auxController.rightTrigger(0.25).whileTrue(
        //         Commands.startEnd(
        //                 () -> shooterFlywheel.setTargetRPM(TEST_SHOOT_RPM),
        //                 shooterFlywheel::stop,
        //                 shooterFlywheel
        //         )
        // );
    }

    /* ================= ORBIT LOGIC ================= */

    private double calculateOrbitOmega() {

        Pose2d cur = drivetrain.getPose();
        boolean isBlue = isBlueAlliance();

        double hubX = isBlue ? 4.5 : 12.0;
        double hubY = 3.0;

        double dx = hubX - cur.getX();
        double dy = hubY - cur.getY();

        double targetAngle = Math.atan2(dy, dx);

        return MathUtil.clamp(
                headingPID.calculate(
                        cur.getRotation().getRadians(),
                        targetAngle
                ),
                -Constants.RobotContainer.MAX_ROT, Constants.RobotContainer.MAX_ROT
        );
    }

    /* ================= SNAP LOGIC ================= */

    private void setSnap(double degrees) {
        // Keep target inside PID continuous-input bounds (-pi..pi)
        snapTarget = MathUtil.angleModulus(Math.toRadians(degrees));
        headingHoldEnabled = true;
        headingTargetInitialized = true;
        orbitMode = false;
        headingPID.reset();
    }

    private double calculateHeadingHoldOmega() {

        double current = drivetrain.getPose().getRotation().getRadians();
        double error = MathUtil.angleModulus(snapTarget - current);

        double omega = headingPID.calculate(current, snapTarget);

        if (Math.abs(error) < Math.toRadians(Constants.RobotContainer.HEADING_HOLD_TOLERANCE_DEG)) {
            return 0.0;
        }

        return MathUtil.clamp(omega,
                -Constants.RobotContainer.MAX_ROT,
                Constants.RobotContainer.MAX_ROT);
    }

    /* ================= SUPPLIERS ================= */

    @SuppressWarnings("unused")
private DoubleSupplier driverX() {
        return () -> applyDeadband(driverController.getLeftY())
                * Constants.RobotContainer.DRIVER_TRANSLATION_INVERT
                * Constants.RobotContainer.MAX_SPEED;
    }

    @SuppressWarnings("unused")
private DoubleSupplier driverY() {
        return () -> applyDeadband(driverController.getLeftX())
                * Constants.RobotContainer.DRIVER_TRANSLATION_INVERT
                * Constants.RobotContainer.MAX_SPEED;
    }

    /* ================= HELPERS ================= */

    @SuppressWarnings("unused")
private Pose2d getAllianceOutpostPose() {
        return isBlueAlliance()
                ? Constants.RobotContainer.BLUE_OUTPOST
                : Constants.RobotContainer.RED_OUTPOST;
    }

    private boolean isBlueAlliance() {
        return DriverStation.getAlliance()
                .orElse(Alliance.Blue) == Alliance.Blue;
    }

    private double applyDeadband(double value) {
        return Math.abs(value) < Constants.RobotContainer.DEADBAND ? 0.0 : value;
    }

    private double getDriverClimberPercent() {
        double up = driverController.getRightTriggerAxis();
        double down = driverController.getLeftTriggerAxis();

        double net = (up - down) * Constants.RobotContainer.CLIMBER_MAX_OUTPUT;
        return Math.abs(net) < Constants.RobotContainer.TRIGGER_DEADBAND ? 0.0 : net;
    }

    private double getDistanceToFuelHubMeters() {
        Translation2d hubCenter = FieldGeometry.getFuelHubCenter();
        return drivetrain.getPose().getTranslation().getDistance(hubCenter);
    }

    private double getDistanceBasedShootRPM() {
        double distanceMeters = getDistanceToFuelHubMeters();
        SmartDashboard.putNumber("AutoShoot/HubDistanceMeters", distanceMeters);
        return shooterFlywheel.getRecommendedRPMForDistanceMeters(distanceMeters);
    }

    private double getShootCommandRPM() {
        boolean useDistanceRPM = SmartDashboard.getBoolean(
            Constants.ShooterTune.USE_DISTANCE_RPM_KEY,
            Constants.ShooterTune.USE_DISTANCE_RPM_DEFAULT
        );

        if (useDistanceRPM) {
            return getDistanceBasedShootRPM();
        }

        return Constants.RobotContainer.TEST_SHOOT_RPM;
    }

    private void publishShooterCommandDashboardDefaults() {
        SmartDashboard.setDefaultBoolean(
            Constants.ShooterTune.USE_DISTANCE_RPM_KEY,
            Constants.ShooterTune.USE_DISTANCE_RPM_DEFAULT
        );
        SmartDashboard.setDefaultBoolean(
            Constants.ShooterTune.PAUSE_FEED_WHEN_BOOST_KEY,
            Constants.ShooterTune.PAUSE_FEED_WHEN_BOOST_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.CONVEYOR_FEED_POWER_KEY,
            Constants.ShooterTune.CONVEYOR_FEED_POWER_DEFAULT
        );
        SmartDashboard.setDefaultNumber(
            Constants.ShooterTune.CONVEYOR_HOLD_POWER_KEY,
            Constants.ShooterTune.CONVEYOR_HOLD_POWER_DEFAULT
        );
    }

    private void registerPathPlannerNamedCommands() {
        // Safe starter durations for event-marker use.
        NamedCommands.registerCommand(
            "AutoIntakeForward1s",
            new RunIntakeForwardAutoCommand(intakeRoller).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoIntakeReverse1s",
            new RunIntakeReverseAutoCommand(intakeRoller).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoTimedShootFromDistance2p5s",
            buildTimedAutoShootFromDistance(2.5)
        );
        NamedCommands.registerCommand(
            "AutoShootFeedDistance2p5s",
            buildTimedAutoShootFromDistance(2.5)
        );
        NamedCommands.registerCommand(
            "AutoShootFeedFixed2p5s",
            buildTimedAutoShootAtRpm(Constants.RobotContainer.TEST_SHOOT_RPM, 2.5)
        );
        NamedCommands.registerCommand(
            "AutoShootFeedNoAlign2p5s",
            buildShootFeedNoAlignAuto(2.5)
        );
        NamedCommands.registerCommand(
            "AutoShootThreeLowerFeed5s",
            buildShootThreeThenLowerArmAndFeedAuto(5.0)
        );
        NamedCommands.registerCommand(
            "AutoConveyorForward1s",
            new RunConveyorForwardAutoCommand(conveyor).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoConveyorReverse1s",
            new RunConveyorReverseAutoCommand(conveyor).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoClimberSequence",
            buildAutoClimberSequence()
        );
    }

    public Command getAutonomousCommand() {
        return null;
    }

    public Command buildTimedAutoShootFromDistance(double durationSec) {
        return new TimedShootAndFeedWhenReadyCommand(
            shooterFlywheel,
            conveyor,
            this::getDistanceBasedShootRPM,
            durationSec
        );
    }

    public Command buildTimedAutoShootAtRpm(double rpm, double durationSec) {
        return new TimedShootAndFeedWhenReadyCommand(
            shooterFlywheel,
            conveyor,
            () -> rpm,
            durationSec
        );
    }

    public Command buildShootFeedNoAlignAuto(double durationSec) {
        return new ShootFeedNoAlignCommand(
            shooterFlywheel,
            conveyor,
            this::getShootCommandRPM
        ).withTimeout(Math.max(0.0, durationSec));
    }

    public Command buildShootThreeThenLowerArmAndFeedAuto(double durationSec) {
        return new ShootThreeThenLowerArmAndFeedCommand(
            shooterFlywheel,
            conveyor,
            intakeArm,
            this::getShootCommandRPM
        ).withTimeout(Math.max(0.0, durationSec));
    }

    public Command buildAutoClimberSequence() {
        return new AutoClimberSequenceCommand(climber);
    }

    public void updateTelemetry() {
        telemetry.telemeterize(drivetrain.getState());
    }

    public void setLedState(BlinkinLedSubsystem.LedState state) {
        ledSubsystem.setState(state);
    }
}
