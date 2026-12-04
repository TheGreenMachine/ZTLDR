package com.team1816.season;

import com.pathplanner.lib.auto.NamedCommands;
import com.team1816.lib.Singleton;
import com.team1816.lib.hardware.factory.RobotFactory;
import com.team1816.season.subsystems.Feeder;
import com.team1816.season.subsystems.Gatekeeper;
import com.team1816.season.subsystems.Intake;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Drives the real {@link RobotContainer} bindings and auto named commands through the command
 * scheduler in simulated time, to check that each mechanism is owned by the right command and
 * goes back to its default when that command ends.
 */
class CommandOwnershipTest {
    private static final double LOOP_SECONDS = 0.02;

    // The robot is built once for all tests, because its hardware (DIO ports, CAN devices) can
    // only be allocated once per JVM. Each test starts from a disabled robot with no commands
    // running and no controller inputs.
    private static RobotContainer robotContainer;
    private static Gatekeeper gatekeeper;
    private static Feeder feeder;
    private static Intake intake;
    private static XboxControllerSim driver;

    @BeforeAll
    static void buildRobot() {
        assertTrue(HAL.initialize(500, 0));
        Singleton.Reset();
        // Use the real ZTLDR configuration (simulated hardware) instead of the test YAML, which
        // has no drivetrain.
        Singleton.registerMock(new RobotFactory("ztldr"));

        robotContainer = new RobotContainer();
        gatekeeper = subsystem(Gatekeeper.class);
        feeder = subsystem(Feeder.class);
        intake = subsystem(Intake.class);
        driver = new XboxControllerSim(0);
    }

    @BeforeEach
    void startDisabled() {
        SimHooks.pauseTiming();
        CommandScheduler.getInstance().cancelAll();
        releaseAllDriverInputs();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        // Let the triggers see the released inputs while disabled, so no binding fires on an
        // edge left over from the previous test.
        runFor(0.04);
    }

    @AfterEach
    void stopEverything() {
        CommandScheduler.getInstance().cancelAll();
        SimHooks.resumeTiming();
    }

    @AfterAll
    static void restoreTestConfig() {
        // Other test classes in this JVM expect the default (test YAML) factory.
        Singleton.Reset();
        DriverStationSim.resetData();
    }

    @Test
    void defaultsRunWhenNothingElseIs() {
        startTeleop();
        runFor(0.1);

        assertEquals("Gatekeeper.close", gatekeeper.getCurrentCommand().getName());
        assertEquals(Gatekeeper.GatekeeperState.CLOSED, gatekeeper.getState());
        assertEquals(Feeder.FeederState.STOPPED, feeder.getState());
        assertEquals(Intake.IntakeState.INTAKE, intake.getState(), "Each match period starts with the intake out");
    }

    @Test
    void holdingRightTriggerShootsAndReleasingReturnsToDefaults() {
        startTeleop();
        runFor(0.1);

        setRightTrigger(true);
        runFor(0.1);
        // Force allowing gatekeeper control is on by default, so feeding starts right away.
        assertEquals(Gatekeeper.GatekeeperState.OPEN, gatekeeper.getState());
        assertEquals(Feeder.FeederState.FEEDING, feeder.getState());

        setRightTrigger(false);
        runFor(0.1);
        assertEquals("Gatekeeper.close", gatekeeper.getCurrentCommand().getName());
        assertEquals(Gatekeeper.GatekeeperState.CLOSED, gatekeeper.getState());
        assertEquals(Feeder.FeederState.STOPPED, feeder.getState());
    }

    @Test
    void changingAimPresetDoesNotInterruptAShot() {
        startTeleop();
        setRightTrigger(true);
        runFor(0.1);
        Command shot = gatekeeper.getCurrentCommand();

        driver.setAButton(true);
        runFor(0.1);

        assertSame(shot, gatekeeper.getCurrentCommand());
        assertEquals(Gatekeeper.GatekeeperState.OPEN, gatekeeper.getState());
    }

    @Test
    void intakeHoldsItsLastStateAfterTheTriggerIsReleased() {
        startTeleop();
        driver.setLeftTriggerAxis(1.0);
        runFor(0.1);
        assertEquals(Intake.IntakeState.INTAKE, intake.getState());

        driver.setLeftTriggerAxis(0.0);
        runFor(0.5);
        assertEquals(Intake.IntakeState.STOW, intake.getState());
    }

    @Test
    void heldShotInAutoDoesNotCancelTheAuto() {
        // Shaped like the "[DM] Center Depot" auto: start shooting, wait, stop shooting, and later
        // shootWithIntake. shootWithIntake uses the gatekeeper, so without proxies the whole auto
        // would own the gatekeeper and starting the held shot would cancel the auto.
        Command auto = Commands.sequence(
            NamedCommands.getCommand("startShooting"),
            Commands.waitSeconds(1),
            NamedCommands.getCommand("stopShooting"),
            Commands.waitSeconds(1),
            NamedCommands.getCommand("shootWithIntake")
        );
        assertFalse(auto.getRequirements().contains(gatekeeper), "Named commands must not make the auto own mechanisms");

        startAuto(auto);
        runFor(0.5);
        assertTrue(auto.isScheduled(), "Starting the held shot must not cancel the auto");
        assertEquals(Gatekeeper.GatekeeperState.OPEN, gatekeeper.getState());

        runFor(1.0);
        assertTrue(auto.isScheduled());
        assertEquals(Gatekeeper.GatekeeperState.CLOSED, gatekeeper.getState());
        assertEquals("Gatekeeper.close", gatekeeper.getCurrentCommand().getName());
    }

    @Test
    void shootWithIntakeShootsWhileAgitatingThenRedeploysTheIntake() {
        Command auto = Commands.sequence(NamedCommands.getCommand("shootWithIntake"));
        startAuto(auto);

        runFor(1.0);
        assertEquals(Gatekeeper.GatekeeperState.OPEN, gatekeeper.getState());
        Intake.IntakeState agitating = intake.getState();
        assertTrue(
            agitating == Intake.IntakeState.STOW || agitating == Intake.IntakeState.HALF_IN,
            "Intake should be agitating, but was " + agitating
        );

        runFor(3.5); // shootWithIntake shoots for 4 seconds
        assertFalse(auto.isScheduled());
        assertEquals(Intake.IntakeState.INTAKE, intake.getState());
        assertEquals(Gatekeeper.GatekeeperState.CLOSED, gatekeeper.getState());
        assertEquals(Feeder.FeederState.STOPPED, feeder.getState());
    }

    // HELPERS

    private void startTeleop() {
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        robotContainer.teleopInit();
    }

    private void startAuto(Command auto) {
        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        robotContainer.autonomousInit();
        CommandScheduler.getInstance().schedule(auto);
    }

    private void setRightTrigger(boolean pressed) {
        driver.setRightTriggerAxis(pressed ? 1.0 : 0.0);
    }

    /** Runs robot loops the same way {@link Robot#robotPeriodic()} does. */
    private static void runFor(double seconds) {
        for (int i = 0; i < Math.round(seconds / LOOP_SECONDS); i++) {
            driver.notifyNewData();
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().run();
            for (var subsystem : Singleton.getSubSystems()) {
                subsystem.applyOutputs();
            }
            SimHooks.stepTiming(LOOP_SECONDS);
        }
    }

    private static <T> T subsystem(Class<T> type) {
        return Singleton.getSubSystems().stream()
            .filter(type::isInstance)
            .map(type::cast)
            .findFirst()
            .orElseThrow();
    }

    private static void releaseAllDriverInputs() {
        driver.setRightTriggerAxis(0.0);
        driver.setLeftTriggerAxis(0.0);
        driver.setAButton(false);
    }
}
