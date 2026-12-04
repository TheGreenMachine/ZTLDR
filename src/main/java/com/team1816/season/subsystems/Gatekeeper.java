package com.team1816.season.subsystems;

import com.ctre.phoenix6.controls.VelocityVoltage;
import com.team1816.lib.hardware.components.motor.IMotor;
import com.team1816.lib.subsystems.ITestableSubsystem;
import com.team1816.lib.util.GreenLogger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.function.BooleanSupplier;

import static com.team1816.lib.Singleton.factory;

public class Gatekeeper extends SubsystemBase implements ITestableSubsystem {
    //CLASS
    public static final String NAME = "gatekeeper";

    private GatekeeperState wantedState = GatekeeperState.CLOSED;

    //MOTORS
    private final IMotor topMotor = (IMotor)factory.getDevice(NAME, "topMotor");

    private final VelocityVoltage voltageReq = new VelocityVoltage(0);

    public Gatekeeper() {
        super();
        GreenLogger.periodicLog(NAME + "/Wanted State", () -> wantedState);
    }

    @Override
    public void periodic() {
        readFromHardware();
    }

    @Override
    public void applyOutputs() {
        topMotor.setControl(voltageReq.withVelocity(wantedState.getTopMotorValue()));
    }

    /**
     * Gets the state the gatekeeper is currently being told to be in.
     *
     * @return The current wanted state.
     */
    public GatekeeperState getState() {
        return wantedState;
    }

    // COMMANDS

    /**
     * Holds the gatekeeper closed. This is the gatekeeper's default command.
     */
    public Command close() {
        return run(() -> wantedState = GatekeeperState.CLOSED).withName("Gatekeeper.close");
    }

    /**
     * Opens the gatekeeper whenever {@code ready} is true and closes it otherwise, re-checking
     * every loop. Runs until interrupted, then closes.
     *
     * @param ready If fuel should currently be let into the shooter.
     */
    public Command openWhen(BooleanSupplier ready) {
        return run(() -> wantedState = ready.getAsBoolean() ? GatekeeperState.OPEN : GatekeeperState.CLOSED)
            .finallyDo(() -> wantedState = GatekeeperState.CLOSED)
            .withName("Gatekeeper.openWhen");
    }

    public enum GatekeeperState {
        OPEN(factory.getConstant(NAME, "topOpenVelocity", 0)),
        CLOSED(factory.getConstant(NAME, "topClosedVelocity", 0));

        private double topMotorValue;

        GatekeeperState(double topMotorValue){
            this.topMotorValue = topMotorValue;
        }

        public double getTopMotorValue() {
            return topMotorValue;
        }
    }
}
