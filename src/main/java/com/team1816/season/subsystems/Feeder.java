package com.team1816.season.subsystems;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.team1816.lib.hardware.components.motor.IMotor;
import com.team1816.lib.subsystems.ITestableSubsystem;
import com.team1816.lib.util.GreenLogger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.function.BooleanSupplier;

import static com.team1816.lib.Singleton.factory;

public class Feeder extends SubsystemBase implements ITestableSubsystem {
    //CLASS
    public static final String NAME = "feeder";

    private FeederState wantedState = FeederState.STOPPED;

    //MOTORS
    private final IMotor feedMotor = (IMotor)factory.getDevice(NAME, "feedMotor");
    private final IMotor agitateMotor = (IMotor)factory.getDevice(NAME, "agitateMotor");

    private final DutyCycleOut feedMotorDutyCycle = new DutyCycleOut(0);
    private final DutyCycleOut agitateMotorDutyCycle = new DutyCycleOut(0);

    public Feeder() {
        super();

        GreenLogger.periodicLog(NAME + "/Wanted State", () -> wantedState);
    }

    @Override
    public void periodic() {
        readFromHardware();
    }

    @Override
    public void applyOutputs() {
        feedMotor.setControl(feedMotorDutyCycle.withOutput(wantedState.getFeedMotorDutyCycle()));
        agitateMotor.setControl(agitateMotorDutyCycle.withOutput(wantedState.getAgitateMotorDutyCycle()));
    }

    /**
     * Gets the state the feeder is currently being told to be in.
     *
     * @return The current wanted state.
     */
    public FeederState getState() {
        return wantedState;
    }

    // COMMANDS

    /**
     * Keeps the feeder stopped. This is the feeder's default command.
     */
    public Command stop() {
        return run(() -> wantedState = FeederState.STOPPED).withName("Feeder.stop");
    }

    /**
     * Feeds whenever {@code ready} is true and stops otherwise, re-checking every loop. Runs
     * until interrupted, then stops.
     *
     * @param ready If fuel should currently be fed into the shooter.
     */
    public Command feedWhen(BooleanSupplier ready) {
        return run(() -> wantedState = ready.getAsBoolean() ? FeederState.FEEDING : FeederState.STOPPED)
            .finallyDo(() -> wantedState = FeederState.STOPPED)
            .withName("Feeder.feedWhen");
    }

    public enum FeederState {
        FEEDING(factory.getConstant(NAME, "feedingDutyCycle", 0),
            factory.getConstant(NAME, "agitateForwardDutyCycle", 0)),
        STOPPED(factory.getConstant(NAME, "stoppedDutyCycle", 0),
            factory.getConstant(NAME, "agitateStoppedDutyCycle", 0));

        private final double feedMotorDutyCycle;
        private final double agitateMotorDutyCycle;

        FeederState(double feedMotorDutyCycle, double agitateMotorDutyCycle) {
            this.feedMotorDutyCycle = feedMotorDutyCycle;
            this.agitateMotorDutyCycle = agitateMotorDutyCycle;
        }

        public double getFeedMotorDutyCycle() {
            return feedMotorDutyCycle;
        }

        public double getAgitateMotorDutyCycle() {
            return agitateMotorDutyCycle;
        }
    }
}
