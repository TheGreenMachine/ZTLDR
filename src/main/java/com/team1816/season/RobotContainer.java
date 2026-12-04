package com.team1816.season;

import com.pathplanner.lib.auto.NamedCommands;
import com.team1816.lib.BaseRobotContainer;
import com.team1816.lib.BaseRobotState;
import com.team1816.lib.Singleton;
import com.team1816.lib.util.GreenLogger;
import com.team1816.season.subsystems.Feeder;
import com.team1816.season.subsystems.Gatekeeper;
import com.team1816.season.subsystems.Intake;
import com.team1816.season.subsystems.Shooter;
import com.team1816.season.subsystems.Superstructure;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;

public class RobotContainer extends BaseRobotContainer {
    // These are assigned in createSuperstructure(), which runs inside the base class constructor,
    // so they must not have initializers here (an initializer would overwrite them with null).
    private Superstructure superstructure;
    private Shooter shooter;
    private Gatekeeper gatekeeper;
    private Intake intake;
    private Feeder feeder;

    public RobotContainer() {
        NamedCommands.registerCommand("InTheZone", new InTheZoneCommand());

        configureDefaultCommands();
        configureBindings();
        registerCommands();

        // call the base to initialize library objects
        // i.e. subsystems that always exist like the drivetrain and path planner
        initializeLibSubSystems();
    }

    @Override
    protected Superstructure createSuperstructure() {
        shooter = Singleton.CreateSubSystem(Shooter.class);
        gatekeeper = Singleton.CreateSubSystem(Gatekeeper.class);
        intake = Singleton.CreateSubSystem(Intake.class);
        feeder = Singleton.CreateSubSystem(Feeder.class);
        superstructure = new Superstructure(swerve, vision, shooter, gatekeeper, intake, feeder);
        return superstructure;
    }

    public void autonomousInit() {
        startMatchPeriod();
    }

    public void teleopInit() {
        startMatchPeriod();
    }

    /**
     * Both match periods start the same way: default aim settings, and the intake out and
     * intaking. Everything else is handled by the default commands.
     */
    private void startMatchPeriod() {
        superstructure.resetForNewMatchPeriod();
        CommandScheduler.getInstance().schedule(intake.setState(Intake.IntakeState.INTAKE));
    }

    /**
     * What each mechanism does when no command is using it. The intake has no default command:
     * it holds whatever state it was last set to.
     */
    private void configureDefaultCommands() {
        swerve.setDefaultCommand(swerve.defaultDrive());
        shooter.setDefaultCommand(shooter.idle());
        gatekeeper.setDefaultCommand(gatekeeper.close());
        feeder.setDefaultCommand(feeder.stop());
    }

    private void configureBindings() {
        // DRIVER CONTROLLER
        // Swerve
        driverController.rightBumper().whileTrue(swerve.brake());
        driverController.povLeft().onTrue(Commands.runOnce(() -> BaseRobotState.hasAccuratePoseEstimate = false));

        // Shooting
        driverController.rightTrigger().whileTrue(superstructure.shoot());

        // Aim settings (these don't interrupt a shot in progress)
        driverController.a().onTrue(shooter.selectPreset(Shooter.ShooterDistanceState.PRESET_CLOSE));
        driverController.leftBumper().onTrue(shooter.selectPreset(Shooter.ShooterDistanceState.PRESET_MIDDLE));
        driverController.y().onTrue(shooter.selectPreset(Shooter.ShooterDistanceState.PRESET_FAR));
        driverController.x().onTrue(shooter.selectAutoAim());

        // Intake
        driverController.leftTrigger()
            .onTrue(intake.setState(Intake.IntakeState.INTAKE))
            .onFalse(intake.setState(Intake.IntakeState.STOW));

        // OPERATOR CONTROLLER
        // Gatekeeper
        operatorController.x().onTrue(superstructure.setForceAllowGatekeeperControl(false));
        operatorController.y().onTrue(superstructure.setForceAllowGatekeeperControl(true));

        // Shooter
        operatorController.povDown().onTrue(Commands.runOnce(shooter::recalibrateTurret));

        // BUTTON BOARD
        // Shooter trims (these don't interrupt a shot in progress)
        buttonBoard.middleLeft().whileTrue(Commands.run(shooter::increaseLaunchVelocityAdjustment));
        buttonBoard.bottomLeft().whileTrue(Commands.run(shooter::decreaseLaunchVelocityAdjustment));
        buttonBoard.middleCenter().whileTrue(Commands.run(shooter::increaseInclineAngleAdjustment));
        buttonBoard.bottomCenter().whileTrue(Commands.run(shooter::decreaseInclineAngleAdjustment));
        buttonBoard.middleRight().whileTrue(Commands.run(shooter::increaseTurretAngleAdjustment));
        buttonBoard.bottomRight().whileTrue(Commands.run(shooter::decreaseTurretAngleAdjustment));
    }

    public final void registerCommands() {
        // NOTE: The time in each shootWithIntake name doesn't match its duration. These durations
        // are the ones the existing autos have been tuned with, so they are kept as they were.
        registerNamedCommand("shootWithIntake", superstructure.shootWhileAgitating(4));
        registerNamedCommand("shootWithIntake4s", superstructure.shootWhileAgitating(3));
        registerNamedCommand("shootWithIntake3s", superstructure.shootWhileAgitating(2));

        registerNamedCommand("waitForDucking", superstructure.waitForDucking());

        registerNamedCommand("startShooting", superstructure.startShooting());
        registerNamedCommand("startShootingForceAllowGatekeeper", superstructure.startShootingAfterInclineRises());
        registerNamedCommand("stopShooting", superstructure.stopShooting());

        registerNamedCommand("fixTurretAngle180", Commands.runOnce(() -> {
            shooter.setAutoAimTurret(false);
            shooter.setTurretFixedAngle(180);
        }));
        registerNamedCommand("distancePresetBrokenInclineAuto", Commands.runOnce(() ->
            shooter.setWantedDistanceState(Shooter.ShooterDistanceState.PRESET_BROKEN_INCLINE_AUTO)
        ));

        registerNamedCommand("intake/stopOut", intake.setState(Intake.IntakeState.STOP_OUT));
    }

    /**
     * Registers a named command for PathPlanner autos, logging when it runs.
     * <p>
     * The command is registered as a proxy. A PathPlanner auto is one big command group, and a
     * group requires every subsystem that any of its commands require, for the entire auto.
     * Without the proxy, the auto would own the shooter, intake, and so on from start to finish,
     * so their default commands could never run between steps, and starting a held shot would
     * cancel the whole auto. A proxy schedules the command on its own, so it only owns its
     * subsystems while it is actually running.
     */
    private static void registerNamedCommand(String name, Command command) {
        NamedCommands.registerCommand(
            name,
            Commands.runOnce(() -> GreenLogger.log("Running named command: " + name))
                .andThen(command.asProxy())
        );
    }
}
