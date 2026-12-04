package com.team1816.lib.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;

public interface ITestableSubsystem extends Subsystem {
    // override  this method to test the subsystem
    default Command TestSubsystem(){
         return null;
     }
    default void readFromHardware() {};

    /**
     * Sends this loop's outputs to the hardware. Called once per loop, after the command
     * scheduler has run, so outputs always reflect what this loop's commands decided. Read
     * inputs in {@link #periodic()} (which runs before commands) and write outputs here.
     */
    default void applyOutputs() {};
}
