package com.team1816.season.subsystems;

import com.pathplanner.lib.util.FlippingUtil;
import com.team1816.lib.BaseRobotState;
import com.team1816.lib.subsystems.BaseSuperstructure;
import com.team1816.lib.subsystems.Vision;
import com.team1816.lib.subsystems.drivetrain.Swerve;
import com.team1816.lib.util.GreenLogger;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;

/**
 * The coordination layer: the only place that combines more than one mechanism into a robot
 * action. Driver bindings and autos both get their multi-mechanism actions from here, so there is
 * one definition of "shoot" for the whole robot.
 * <p>
 * The superstructure does not control any mechanism directly. Every method here returns a
 * command built from the subsystems' own commands, and those take ownership of each subsystem
 * through the command scheduler. When a command ends, each subsystem's default command takes
 * over again.
 */
public class Superstructure extends BaseSuperstructure {
    /** Drive speed caps while shooting in teleop, so the turret can keep up. */
    private static final double SHOOTING_LINEAR_SPEED_LIMIT_MPS = 0.55;
    private static final double SHOOTING_ANGULAR_SPEED_LIMIT_RAD_PER_SEC = 1.5;

    private final Shooter shooter;
    private final Gatekeeper gatekeeper;
    private final Intake intake;
    private final Feeder feeder;

    /**
     * If fuel should be fed into the shooter without first checking that the shooter is aimed.
     * This is so we can still shoot if something is wrong with the shooter and it thinks it is
     * never aimed. This is a setting, not control of a mechanism, so changing it never interrupts
     * a running command.
     */
    private boolean forceAllowGatekeeperControl = true;

    /**
     * Shots started by the {@link #startShooting()} family of commands, which keep running until
     * {@link #stopShooting()} cancels them.
     */
    private final Command heldShot;
    private final Command heldShotAfterInclineRises;

    public Superstructure(
        Swerve swerve, Vision vision, Shooter shooter, Gatekeeper gatekeeper, Intake intake, Feeder feeder
    ) {
        super(swerve, vision);
        this.shooter = shooter;
        this.gatekeeper = gatekeeper;
        this.intake = intake;
        this.feeder = feeder;

        heldShot = shoot().withName("Superstructure.heldShot");
        heldShotAfterInclineRises = shoot(0.25).withName("Superstructure.heldShotAfterInclineRises");

        GreenLogger.periodicLog("superstructure/Force Allowing Gatekeeper Control", () -> forceAllowGatekeeperControl);
        GreenLogger.periodicLog("superstructure/Ready To Feed", this::isReadyToFeed);
    }

    /**
     * Resets the settings each match period starts with, and stops any shot held over from the
     * previous period.
     */
    public void resetForNewMatchPeriod() {
        heldShot.cancel();
        heldShotAfterInclineRises.cancel();
        shooter.resetAimSettings();
        forceAllowGatekeeperControl = true;
    }

    // SHOOTING

    /**
     * Shoots for as long as it runs. Raises the incline and spins up the launch motors, then feeds
     * fuel through the gatekeeper whenever the shooter is aimed (or always, if force allowing
     * gatekeeper control). In teleop in the alliance zone, also caps the drive speed so the turret
     * can keep up. When interrupted, every mechanism goes back to its default: gatekeeper closed,
     * feeder stopped, incline ducked, launch motors idle.
     */
    public Command shoot() {
        return shoot(0).withName("Superstructure.shoot");
    }

    /**
     * Like {@link #shoot()}, but waits {@code feedDelaySeconds} after starting before feeding. Use
     * a delay when force allowing gatekeeper control, which would otherwise feed fuel into an
     * incline that is still rising out of its ducked position.
     */
    private Command shoot(double feedDelaySeconds) {
        Command feed = Commands.parallel(
            gatekeeper.openWhen(this::isReadyToFeed),
            feeder.feedWhen(this::isReadyToFeed)
        );
        if (feedDelaySeconds > 0) {
            feed = Commands.waitSeconds(feedDelaySeconds).andThen(feed);
        }
        return Commands.parallel(
            shooter.aimAndSpinUp(),
            feed,
            swerve.limitDriveSpeedWhile(
                () -> DriverStation.isTeleop() && isInAllianceZone(),
                SHOOTING_LINEAR_SPEED_LIMIT_MPS,
                SHOOTING_ANGULAR_SPEED_LIMIT_RAD_PER_SEC
            )
        );
    }

    /**
     * Shoots for {@code seconds} while agitating the intake to push fuel toward the feeder, then
     * puts the intake back out to intake.
     *
     * @param seconds How long to shoot for.
     */
    public Command shootWhileAgitating(double seconds) {
        return Commands.sequence(
            Commands.race(
                shoot(),
                intake.agitate(),
                Commands.waitSeconds(seconds)
            ),
            intake.setState(Intake.IntakeState.INTAKE)
        ).withName("Superstructure.shootWhileAgitating(" + seconds + ")");
    }

    /**
     * Starts a shot that keeps running after this command finishes, until {@link #stopShooting()}.
     * For autos that need to shoot across several steps.
     */
    public Command startShooting() {
        return Commands.runOnce(() -> CommandScheduler.getInstance().schedule(heldShot))
            .withName("Superstructure.startShooting");
    }

    /**
     * Like {@link #startShooting()}, but waits 0.25 seconds before feeding, giving the incline
     * time to rise out of its ducked position when force allowing gatekeeper control.
     */
    public Command startShootingAfterInclineRises() {
        return Commands.runOnce(() -> CommandScheduler.getInstance().schedule(heldShotAfterInclineRises))
            .withName("Superstructure.startShootingAfterInclineRises");
    }

    /**
     * Stops a shot started by {@link #startShooting()} or {@link #startShootingAfterInclineRises()}.
     */
    public Command stopShooting() {
        return Commands.runOnce(() -> {
            heldShot.cancel();
            heldShotAfterInclineRises.cancel();
        }).withName("Superstructure.stopShooting");
    }

    /**
     * Stops any held shot and waits until the incline is low enough to drive under the trench.
     */
    public Command waitForDucking() {
        return stopShooting()
            .andThen(Commands.waitUntil(shooter::isInclineDucked))
            .withName("Superstructure.waitForDucking");
    }

    // SETTINGS

    /**
     * Sets if the gatekeeper should feed without first checking that the shooter is aimed. This
     * is so we can still shoot if something is wrong with the shooter and it thinks it is never
     * aimed.
     *
     * @param shouldForceAllow If feeding should skip the aimed check.
     */
    public Command setForceAllowGatekeeperControl(boolean shouldForceAllow) {
        return Commands.runOnce(() -> forceAllowGatekeeperControl = shouldForceAllow)
            .withName("Superstructure.setForceAllowGatekeeperControl(" + shouldForceAllow + ")");
    }

    // CONDITIONS

    /**
     * If fuel should be let into the shooter right now.
     */
    private boolean isReadyToFeed() {
        return shooter.isAimed() || forceAllowGatekeeperControl;
    }

    private boolean isInAllianceZone() {
        // This has a lot of overlap with part of the getTargetTranslation3d method in the shooter
        // and should probably be a single method used in both places.
        double ROBOT_STARTING_LINE = 4.2684;
        Pose2d robotPose = BaseRobotState.robotPose;
        double robotXMeters = robotPose.getX();
        boolean isBlueAlliance = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Blue;
        return isBlueAlliance
            ? robotXMeters < ROBOT_STARTING_LINE
            : robotXMeters > FlippingUtil.fieldSizeX - ROBOT_STARTING_LINE;
    }
}
