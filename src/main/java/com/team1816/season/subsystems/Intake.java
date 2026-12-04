package com.team1816.season.subsystems;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.team1816.lib.hardware.components.motor.IMotor;
import com.team1816.lib.subsystems.ITestableSubsystem;
import com.team1816.lib.util.GreenLogger;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static com.team1816.lib.Singleton.factory;

public class Intake extends SubsystemBase implements ITestableSubsystem {
    //CLASS
    public static final String NAME = "intake";

    private IntakeState wantedState = IntakeState.STOW;

    private FlipperPosition wantedFlipperPosition = FlipperPosition.IN;
    private double wantedIntakeDutyCycle = 0;

    //MOTORS
    private final IMotor intakeMotor = (IMotor) factory.getDevice(NAME, "intakeMotor");
    private final IMotor flipperMotor = (IMotor) factory.getDevice(NAME, "flipperMotor");

    private final DutyCycleOut dutyCycleOut = new DutyCycleOut(0);
    private final MotionMagicExpoVoltage flipperMotorPositionRequest = new MotionMagicExpoVoltage(0);

    private final double FLIPPER_MOTOR_OUT_POSITION;
    private final double FLIPPER_MOTOR_IN_POSITION;
    private final double FLIPPER_MOTOR_HALF_IN_POSITION;

    //MECHANISMS
    private double currentPosition = 0;
    private static final double ROTATIONS_TO_DEGREES_RATIO = 1;
    private Mechanism2d intakeMech = new Mechanism2d(3, 3, new Color8Bit(50, 15, 50));
    private MechanismRoot2d intakeMechRoot = intakeMech.getRoot("Intake Root", 0, 1);
    private MechanismLigament2d intakeAngleML = intakeMechRoot.append(
        new MechanismLigament2d("Intake Angle", 1.5, 0));

    public Intake () {
        super();
        SmartDashboard.putData("Intake", intakeMech);
        FLIPPER_MOTOR_OUT_POSITION = factory.getConstant(NAME, "flipperMotorOutPosition", 0);
        FLIPPER_MOTOR_IN_POSITION = factory.getConstant(NAME, "flipperMotorInPosition", 0);
        FLIPPER_MOTOR_HALF_IN_POSITION = factory.getConstant(NAME, "flipperMotorHalfInPosition", 0);

        GreenLogger.periodicLog(NAME + "/Wanted State", () -> wantedState);
        GreenLogger.periodicLog(NAME + "/Wanted Flipper Position", () -> wantedFlipperPosition);
        GreenLogger.periodicLog(NAME + "/Wanted Intake Duty Cycle", () -> wantedIntakeDutyCycle);
    }

    @Override
    public void periodic() {
        readFromHardware();
    }

    @Override
    public void readFromHardware() {
        currentPosition = flipperMotor.getMotorPosition();

        intakeAngleML.setAngle(currentPosition * ROTATIONS_TO_DEGREES_RATIO);
    }

    @Override
    public void applyOutputs() {
        wantedIntakeDutyCycle = wantedState.getIntakeMotorValue();
        wantedFlipperPosition = wantedState.getFlipperMotorPosition();

        setIntakeSpeed(wantedIntakeDutyCycle);
        setFlipperPosition(wantedFlipperPosition);
    }

    private void setIntakeSpeed(double velocity) {
        intakeMotor.setControl(dutyCycleOut.withOutput(velocity));
    }

    private void setFlipperPosition(FlipperPosition position) {
        switch (position) {
            case IN -> flipperMotor.setControl(flipperMotorPositionRequest.withPosition(FLIPPER_MOTOR_IN_POSITION));
            case OUT -> flipperMotor.setControl(flipperMotorPositionRequest.withPosition(FLIPPER_MOTOR_OUT_POSITION));
            case HALF_IN -> flipperMotor.setControl(flipperMotorPositionRequest.withPosition(FLIPPER_MOTOR_HALF_IN_POSITION));
        }
    }

    /**
     * Gets the state the intake is currently being told to be in.
     *
     * @return The current wanted state.
     */
    public IntakeState getState() {
        return wantedState;
    }

    // COMMANDS

    /**
     * Sets the intake to {@code state} and finishes immediately. The intake has no default
     * command, so it holds this state until another intake command changes it.
     *
     * @param state The state to put the intake in.
     */
    public Command setState(IntakeState state) {
        return runOnce(() -> wantedState = state).withName("Intake.setState(" + state + ")");
    }

    /**
     * Repeatedly moves the flipper between stowed and half in to push fuel toward the feeder.
     * Runs until interrupted, leaving the intake in whichever of the two states it was in.
     */
    public Command agitate() {
        return Commands.repeatingSequence(
            setState(IntakeState.STOW),
            Commands.waitSeconds(0.3),
            setState(IntakeState.HALF_IN),
            Commands.waitSeconds(0.3)
        ).withName("Intake.agitate");
    }

    public enum FlipperPosition {
        IN,
        OUT,
        HALF_IN
    }

    public enum IntakeState {
        STOW(
            factory.getConstant(NAME, "intakeSlowSpeed", .1, true),
            FlipperPosition.IN
        ),
        INTAKE(
            factory.getConstant(NAME, "intakeOnSpeed", .5, true),
            FlipperPosition.OUT
        ),
        OUTTAKE(
            factory.getConstant(NAME, "outtakeSpeed", -0.5, true),
            FlipperPosition.OUT
        ),
        STOP_OUT(
            0,
            FlipperPosition.OUT
        ),
        HALF_IN(
            factory.getConstant(NAME, "intakeOnSpeed", .5, true),
            FlipperPosition.HALF_IN
        );

        private double intakeMotorValue;
        private final FlipperPosition flipperMotorPosition;

        IntakeState(double speed, FlipperPosition flipperMotorPosition) {
            this.intakeMotorValue = speed;
            this.flipperMotorPosition = flipperMotorPosition;
        }

        private void adjustIntakeMotorSetPoint(double adjustValue){
            this.intakeMotorValue += adjustValue;
        }

        public double getIntakeMotorValue() {
            return intakeMotorValue;
        }

        private FlipperPosition getFlipperMotorPosition() {
            return flipperMotorPosition;
        }
    }
}
