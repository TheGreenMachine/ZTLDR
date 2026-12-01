package com.team1816.season;

import com.pathplanner.lib.auto.NamedCommands;
import com.team1816.lib.BaseRobotContainer;
import com.team1816.lib.BaseRobotState;
import com.team1816.lib.util.GreenLogger;
import com.team1816.season.subsystems.Superstructure;
import edu.wpi.first.wpilibj2.command.Commands;

public class RobotContainer extends BaseRobotContainer {
    private Superstructure superstructure;

    public RobotContainer() {
        NamedCommands.registerCommand("InTheZone", new InTheZoneCommand());

        configureBindings();
        registerCommands();

        // call the base to initialize library objects
        // i.e. subsystems that always exist like the drivetrain and path planner
        initializeLibSubSystems();
    }

    @Override
    protected Superstructure createSuperstructure() {
        superstructure = new Superstructure(swerve, vision);
        return superstructure;
    }

    public void autonomousInit() {
        superstructure.setWantedSuperState(Superstructure.WantedSuperState.DEFAULT);
        superstructure.setSuperstructureWantedSwerveState(Superstructure.WantedSwerveState.AUTOMATIC_DRIVING);
        superstructure.setSuperstructureWantedShooterDistanceState(Superstructure.WantedShooterDistanceState.AUTOMATIC);
        superstructure.setInclineDucking(true);
        superstructure.setTurretFixedAngle(0);
        superstructure.setAutoAimTurret(true);
        superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.CLOSE);
        superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.INTAKE);
        superstructure.forceAllowGatekeeperControl(true);
    }

    public void teleopInit() {
        superstructure.setWantedSuperState(Superstructure.WantedSuperState.DEFAULT);
        superstructure.setSuperstructureWantedSwerveState(Superstructure.WantedSwerveState.MANUAL_DRIVING);
        superstructure.setSuperstructureWantedShooterDistanceState(Superstructure.WantedShooterDistanceState.AUTOMATIC);
        superstructure.setInclineDucking(true);
        //superstructure.setRobotPose();
        superstructure.setTurretFixedAngle(0);
        superstructure.setAutoAimTurret(true);
        superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.CLOSE);
        superstructure.forceAllowGatekeeperControl(true);
        superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.INTAKE);
    }

    private void configureBindings() {
        // DRIVER CONTROLLER
        // Swerve
        driverController.rightBumper().onTrue(Commands.runOnce(() ->
            superstructure.setSuperstructureWantedSwerveState(Superstructure.WantedSwerveState.BRAKE)
        ))
            .onFalse(Commands.runOnce(() ->
                superstructure.setSuperstructureWantedSwerveState(Superstructure.WantedSwerveState.MANUAL_DRIVING)
            ));

        driverController.povLeft().onTrue(Commands.runOnce(() -> BaseRobotState.hasAccuratePoseEstimate = false));

        // Gatekeeper
        driverController.rightTrigger().onTrue(Commands.runOnce(() -> {
            superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.OPEN);
            superstructure.setInclineDucking(false);
        }))
            .onFalse(Commands.runOnce(() -> {
                superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.CLOSE);
                superstructure.setInclineDucking(true);
            }));

        // Shooter
        driverController.a().onTrue(Commands.runOnce(() -> {
            superstructure.setSuperstructureWantedShooterDistanceState(Superstructure.WantedShooterDistanceState.PRESET_CLOSE);
            superstructure.setTurretFixedAngle(0);
            superstructure.setAutoAimTurret(false);
        }));
//        driverController.b().onTrue(Commands.runOnce(() -> {
//            superstructure.setSuperstructureWantedShooterDistanceState(Superstructure.WantedShooterDistanceState.PRESET_MIDDLE);
//            superstructure.setTurretFixedAngle(0);
//            superstructure.setAutoAimTurret(false);
//        }));
        driverController.y().onTrue(Commands.runOnce(() -> {
            superstructure.setSuperstructureWantedShooterDistanceState(Superstructure.WantedShooterDistanceState.PRESET_FAR);
            superstructure.setTurretFixedAngle(0);
            superstructure.setAutoAimTurret(false);
        }));
        driverController.x().onTrue(Commands.runOnce(() -> {
            superstructure.setSuperstructureWantedShooterDistanceState(Superstructure.WantedShooterDistanceState.AUTOMATIC);
            superstructure.setAutoAimTurret(true);
        }));

        // Intake
        driverController.leftTrigger().onTrue(Commands.runOnce(() ->
                superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.INTAKE)
            ))
            .onFalse(Commands.runOnce(() ->
                superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.STOW)
            ));


        //driverController.leftBumper().onTrue(Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.INTAKE)));
        //driverController.rightBumper().onTrue(Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.STOW)));


        // OPERATOR CONTROLLER
        // Gatekeeper
        operatorController.x().onTrue(Commands.runOnce(() ->
            superstructure.forceAllowGatekeeperControl(false))
        );
        operatorController.y().onTrue(Commands.runOnce(() ->
            superstructure.forceAllowGatekeeperControl(true))
        );

        // Shooter
        operatorController.povDown().onTrue(Commands.runOnce(() -> superstructure.recalibrateTurret()));


        // BUTTON BOARD
        // Shooter
        buttonBoard.middleLeft().whileTrue(Commands.run(() -> superstructure.increaseLaunchVelocityAdjustment()));
        buttonBoard.bottomLeft().whileTrue(Commands.run(() -> superstructure.decreaseLaunchVelocityAdjustment()));
        buttonBoard.middleCenter().whileTrue(Commands.run(() -> superstructure.increaseInclineAngleAdjustment()));
        buttonBoard.bottomCenter().whileTrue(Commands.run(() -> superstructure.decreaseInclineAngleAdjustment()));
        buttonBoard.middleRight().whileTrue(Commands.run(() -> superstructure.increaseTurretAngleAdjustment()));
        buttonBoard.bottomRight().whileTrue(Commands.run(() -> superstructure.decreaseTurretAngleAdjustment()));
    }

    public final void registerCommands() {
        NamedCommands.registerCommand("shootWithIntake", Commands.sequence(
            Commands.runOnce(() -> GreenLogger.log("Running named command: shootWithIntake")),
            Commands.runOnce(() -> superstructure.setInclineDucking(false)),
            Commands.runOnce(() -> Commands.waitSeconds(1)),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.OPEN)),
            Commands.race(
                Commands.repeatingSequence(
                    Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.STOW)),
                    Commands.waitSeconds(0.3),
                    Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.HALF_IN)),
                    Commands.waitSeconds(0.3)
                ),
                Commands.waitSeconds(4)
            ),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.INTAKE)),
            Commands.runOnce(() -> superstructure.setInclineDucking(true)),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.CLOSE))
        ));
        NamedCommands.registerCommand("shootWithIntake4s", Commands.sequence(
            Commands.runOnce(() -> GreenLogger.log("Running named command: shootWithIntake4s")),
            Commands.runOnce(() -> superstructure.setInclineDucking(false)),
            Commands.runOnce(() -> Commands.waitSeconds(1)),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.OPEN)),
            Commands.race(
                Commands.repeatingSequence(
                    Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.STOW)),
                    Commands.waitSeconds(0.3),
                    Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.HALF_IN)),
                    Commands.waitSeconds(0.3)
                ),
                Commands.waitSeconds(3)
            ),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.INTAKE)),
            Commands.runOnce(() -> superstructure.setInclineDucking(true)),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.CLOSE))
        ));
        NamedCommands.registerCommand("shootWithIntake3s", Commands.sequence(
            Commands.runOnce(() -> GreenLogger.log("Running named command: shootWithIntake3s")),
            Commands.runOnce(() -> superstructure.setInclineDucking(false)),
            Commands.runOnce(() -> Commands.waitSeconds(1)),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.OPEN)),
            Commands.race(
                Commands.repeatingSequence(
                    Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.STOW)),
                    Commands.waitSeconds(0.3),
                    Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.HALF_IN)),
                    Commands.waitSeconds(0.3)
                ),
                Commands.waitSeconds(2)
            ),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.INTAKE)),
            Commands.runOnce(() -> superstructure.setInclineDucking(true)),
            Commands.runOnce(() -> superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.CLOSE))
        ));

        NamedCommands.registerCommand("waitForDucking", Commands.parallel(
            Commands.runOnce(() -> GreenLogger.log("Running named command: waitForDucking")),
            Commands.runOnce(() -> superstructure.setInclineDucking(true)),
            Commands.waitUntil(superstructure::isInclineDucked)
        ));

        NamedCommands.registerCommand("startShooting", Commands.runOnce(() -> {
            GreenLogger.log("Running named command: startShooting");
            superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.OPEN);
            superstructure.setInclineDucking(false);
        }));
        // Since it will let us shoot even if it is ducked if force allowing gatekeeper control,
        // we have to add a manual wait to allow the incline to go up from ducking before opening
        // the gatekeeper.
        NamedCommands.registerCommand("startShootingForceAllowGatekeeper", Commands.sequence(
            Commands.runOnce(() -> {
                GreenLogger.log("Running named command: startShootingForceAllowGatekeeper");
                superstructure.setInclineDucking(false);
            }),
            Commands.waitSeconds(0.25),
            Commands.runOnce(() ->
                superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.OPEN)
            )
        ));
        NamedCommands.registerCommand("stopShooting", Commands.runOnce(() -> {
            GreenLogger.log("Running named command: stopShooting");
            superstructure.setSuperstructureWantedGatekeeperState(Superstructure.WantedGatekeeperState.CLOSE);
            superstructure.setInclineDucking(true);
        }));

        NamedCommands.registerCommand("fixTurretAngle180", Commands.parallel(
            Commands.runOnce(() -> GreenLogger.log("Running named command: fixTurretAngle180")),
            Commands.runOnce(() -> superstructure.setAutoAimTurret(false)),
            Commands.runOnce(() -> superstructure.setTurretFixedAngle(180))
        ));

        NamedCommands.registerCommand("distancePresetBrokenInclineAuto", Commands.parallel(
            Commands.runOnce(() -> GreenLogger.log("Running named command: distancePresetBrokenInclineAuto")),
            Commands.runOnce(() ->
                superstructure.setSuperstructureWantedShooterDistanceState(Superstructure.WantedShooterDistanceState.PRESET_BROKEN_INCLINE_AUTO)
            )
        ));

        NamedCommands.registerCommand("intake/stopOut", Commands.parallel(
            Commands.runOnce(() -> GreenLogger.log("Running named command: intake/stopOut")),
            Commands.runOnce(() ->
                superstructure.setSuperstructureWantedIntakeState(Superstructure.WantedIntakeState.STOP_OUT)
            )
        ));
    }
}
