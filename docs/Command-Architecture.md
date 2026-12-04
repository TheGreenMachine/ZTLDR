# Command Architecture

This document records a review of how several FRC teams structure their robot code and handle
commands, the design we chose for ZTLDR, and the refactor that moved ZTLDR to it.

- [1. Comparing team codebases](#1-comparing-team-codebases)
- [2. How each team handles commands](#2-how-each-team-handles-commands)
- [3. The design we chose](#3-the-design-we-chose)
- [4. What the design means](#4-what-the-design-means)
- [5. The ZTLDR refactor](#5-the-ztldr-refactor)
- [6. How to add new behavior](#6-how-to-add-new-behavior)

---

## 1. Comparing team codebases

We compared 15 robot projects: 5 of ours (K-9, ZTLDR, Zmule, Zmule-orig, Zone) and 10 from other
teams. We read each project's package structure, plus the key files (subsystems, superstructures,
base classes) of the strongest ones.

| # | Repo | Pattern | Notes |
|---|---|---|---|
| 1 | **6328 Mechanical Advantage 2026** | AdvantageKit hardware interfaces, log replay, sim | The cleanest code. Each subsystem reads inputs in `periodic()` and writes outputs in `periodicAfterScheduler()`. Live-tunable gains, a simulator for every mechanism, battery logging, its own trajectory generation and vision (Northstar). Small files that each do one job. |
| 2 | **2910 / JITB 2026** | AdvantageKit + state-machine superstructure + generic base subsystems | The most reusable design. Its superstructure separates the state commands *want* from the state the robot is *in*. Generic `ServoMotorSubsystem` / `RollerMotorSubsystem` base classes make a new mechanism mostly a config object. |
| 3 | **686 Bovine 2026** | AdvantageKit, very complete | 6328's pattern plus the most utility code (LEDs, fault alerts, 3D mechanism models, shot calculators). Sprawling (192 files), with "automations" as their own layer. |
| 4 | **KnightKrawler Pre-2027-Biocore** | Already on 2027 features | OpModes, Commands V3, QuestNav. Good lib/season split. Worth watching for 2027. |
| 5 | **Spartronics 2026** | Conventional, uses YAGSL | Nicely layered vision pipeline, but big subsystem classes and no hardware interface layer. |
| 6 | **TheGreenMachine ZTLDR / Zmule** | YAML config + `RobotFactory` + `Singleton` | See below. |
| 7 | KnightKrawler 2025/2026, Automatons, Team2530 | Flat, close to the WPILib template | Fine for one season, little architecture to borrow. |

6328's public release ships only the simulation versions of most hardware interfaces, so it's a
reference for architecture, not code that runs on a real robot as-is.

### Our strengths
- Each robot is configured from its own YAML file (`k9.yml`, `ztldr.yml`, `zmule.yml`), with a
  hardware factory and "ghost" devices standing in for missing hardware.
- A clean `lib` / `season` split that has carried from K-9 to ZTLDR to Zmule.
- **Ours are the only repos with unit tests.** Every other team, including 6328, has none.
- Much simpler than the old Zone (2025) code: about 70 files instead of 159.

### Our weaknesses
1. **No hardware interface layer and no log replay.** Subsystems talk to `IMotor` and `factory`
   directly, so you can't replay a match log through the code, and simulation relies on ghost
   devices rather than physics.
2. **`Singleton.CreateSubSystem(...)` with a static `factory`** works as a hidden global lookup.
   Dependencies don't show up in constructors.
3. **The superstructure was half-built** (addressed by the refactor in section 5).
4. Logging uses `GreenLogger.periodicLog` with lambdas rather than auto-logged input classes, and
   gains are tuned in YAML rather than live.

### What to take from each
Keep our YAML config, factory and tests. Add 6328's hardware interface layer
(`XxxIO` / `XxxIOTalonFX` / `XxxIOSim`) and its separate after-scheduler output step, and 2910's
generic Servo/Roller base subsystems.

---

## 2. How each team handles commands

There are about five approaches across the repos.

### 2.1 Superstructure state machine (2910/JITB, old ZTLDR, KnightKrawler 2026)
Buttons don't run robot actions. Each one is a one-line `runOnce` that sets an enum, e.g.
`superStructure.setWantedStateCommand(SCORE_ON_MOVE)` on press and `DEFAULT_STATE` on release. The
superstructure's `periodic()` turns the wanted state into the current state and runs one method
per state (`scoringOnTheMove()`, `passing()`, `homing()`), which set each subsystem's own wanted
state.

In 2910, `handleStateTransitions()` just maps each wanted state to its current state one-to-one, so
the second enum adds nothing. The real logic is inside each state method, such as "only feed when
the shooter `isAtShotConditions()` and the swerve `isAtDesiredRotation()`".

### 2.2 Composing commands with triggers (6328)
Subsystems provide small command factories (`hood.runTrackTargetCommand()`,
`Commands.startEnd(() -> kicker.setGoal(LAUNCH), () -> kicker.setGoal(STOP), kicker)`), and
`RobotContainer` combines them with chained triggers:

```java
primary.leftBumper()
    .whileTrue(drive-while-launching).whileTrue(flywheel track).whileTrue(hood track)
    .and(launch params valid).and(hub active).and(inTolerance.debounce(0.1))
    .whileTrue(parallel(hopper LAUNCH, kicker LAUNCH, compact))
```

This is idiomatic WPILib: subsystem requirements, interruption, and end handlers all work.

### 2.3 Commands plus "automations" (686)
Commands like 6328's, plus an `automationsLoop` of `Runnable` classes (`AutoFeed`,
`IntakeDeployHysteresis`) that watch robot state and schedule commands themselves. Powerful, but
behavior is spread out: the drive trigger has to list every aim command as
`!aimAtHubXCommand.isScheduled()` to avoid conflicts.

### 2.4 Named composite commands (Spartronics)
A `SuperstructureCommands` class has one factory per robot mode (`trench()`, `tower()`,
`shooting()`, `stowed()`, `climb()`), each building a command group across several mechanisms.

### 2.5 Classic command classes / ad hoc (Team2530, Automatons)
One `Command` subclass per action, some missing `addRequirements`; or commands wrapped in
`InstantCommand(() -> scheduler.schedule(...asProxy()))`, which works around the scheduler rather
than using it.

### Comparison

| | Easy to follow | Correct with conflicts and interruption | Scales with the robot |
|---|---|---|---|
| 2910 state machine | Best: one file, one `switch`, wanted and current state logged | Weak: no requirements, so the superstructure must handle every conflict itself | The file keeps growing |
| 6328 triggers | Medium: dense trigger chains | Best | Good |
| 686 automations | Hardest | Good | Good, but scattered |
| Spartronics named commands | Good | Good | Good |

### What was wrong with old ZTLDR
ZTLDR had 2910's skeleton but didn't really use it:
- Only 3 super states (`DEFAULT`, `CLIMB_L1`, `CLIMB_L3`). Most behavior came from separate setters:
  swerve state, gatekeeper state, intake state, shooter-distance state, `setTurretFixedAngle`,
  `setAutoAimTurret`.
- One button often set 2-3 of these at once, so the robot's real state was a combination no single
  enum showed.
- Some bindings bypassed the superstructure (`BaseRobotState.hasAccuratePoseEstimate = false`).

---

## 3. The design we chose

**Command-based ownership at the bottom, one coordination layer on top.** Each mechanism is
controlled only through the command scheduler. Commands that need several mechanisms live in one
place, and both buttons and autos use that place.

### Rules
1. **One owner per motor at a time.** A mechanism is controlled either by the scheduler's
   requirements or by a superstructure, never a mix. 2910's `defaultState()` shows the cost of
   mixing: it checks `swerve.getWantedState() != SEEK && != SET_STATOR_CURRENT_LIMIT && != ROTATION_LOCK && !isFollowingPath()`
   to work out by hand who controls the drivetrain.
2. **Buttons say what the driver wants, not motor values.** `shoot`, `intake`, `stow`.
3. **Teleop and autos use the same commands.** 2910 has separate `AUTO_SCORE` / `AUTO_PASS` states,
   which are second copies of the scoring logic that can drift apart.
4. **Each mechanism enforces its own safety limits** (clamping, not moving until zeroed, braking when
   disabled), no matter who asks.
5. **Outputs are applied once per loop, after all decisions** (6328's `periodicAfterScheduler()`).
   Otherwise behavior depends on which subsystem's `periodic()` runs first.
6. **A two-state machine needs real transitions.** If "wanted" always maps one-to-one to "current",
   drop the second enum. It's only worth having when a transition waits for a condition or must
   pass through another state.
7. **Log everything**: each mechanism's goal and which commands are running.

### Layers

```
Bindings / Autos
      │  call only ↓
Superstructure (a library of commands: shoot(), intake(), stow(), climb())
      │  combine ↓
Subsystem commands (flywheel.track(), hood.track(), kicker.feed()), each requiring its own subsystem
      │  apply outputs once per loop, enforce their own limits ↓
IO layer (hardware or simulation)
```

### When to use a state machine instead
When mechanisms can physically collide (an elevator, arm and wrist sharing space), you need a graph
of allowed moves with guard conditions: the arm can't rotate below height X, and going from L4 to
stow passes through a safe pose. Put that state machine **inside one subsystem that owns all the
coupled motors**, and expose it through commands like `arm.goTo(Pose.L4)`. ZTLDR's 2026 mechanisms
(intake, feeder, gatekeeper, shooter) are only loosely connected, so it doesn't need one.

---

## 4. What the design means

The design splits two jobs: **who is allowed to control each mechanism right now** (bottom) and
**what the robot as a whole should be doing** (top).

### Bottom: the scheduler decides who controls each mechanism
Each subsystem is a resource. A command that moves a mechanism declares it as a requirement
(automatically when built with `subsystem.run(...)`, `runOnce(...)` or `startEnd(...)`). The
scheduler then enforces:

- **Only one command uses a subsystem at a time.** Scheduling a command that needs the hopper
  interrupts whatever had it.
- **An interrupted or finished command runs its `end()`**, which is where it stops its motor.
- **When no command is using a subsystem, its default command runs.**

So nothing needs hand-written checks to work out who's in charge. At this level a subsystem only
holds its goal, enforces its own safety, and applies its outputs. It never decides *when* to feed,
only *how* to feed safely when told to.

### Top: one place combines mechanisms into robot actions
Something still has to say "to shoot, spin up, aim, and feed only once ready". That logic lives in
the `Superstructure`, whose public methods return commands. Bindings don't combine mechanisms, autos
don't, and subsystems don't reach into each other. To answer "why didn't it shoot?", there's one
method to read.

### A button press, end to end
1. The driver holds the right trigger, which schedules `superstructure.shoot()`.
2. That command requires the shooter, gatekeeper and feeder. The scheduler interrupts anything that
   owned them.
3. The shooter raises the incline and spins up. The gatekeeper and feeder feed whenever
   `isReadyToFeed()` is true.
4. Each subsystem applies its outputs after the scheduler.
5. The driver releases. `shoot()` ends, each subsystem's `end()` stops it, and the default commands
   take over again.

---

## 5. The ZTLDR refactor

Branch: `refactor/command-based-superstructure` (from `logging`).

### Subsystems
| Subsystem | Default command | Commands |
|---|---|---|
| `Shooter` | `idle()`: incline ducked, launch motors idle | `aimAndSpinUp()` |
| `Gatekeeper` | `close()` | `openWhen(BooleanSupplier ready)` |
| `Feeder` | `stop()` | `feedWhen(BooleanSupplier ready)` |
| `Intake` | none: holds its last state | `setState(IntakeState)`, `agitate()` |
| `Swerve` (lib) | `defaultDrive()`: joysticks in teleop, path following in auto | `brake()`, `limitDriveSpeedWhile(...)` |

Default commands are all set in `RobotContainer.configureDefaultCommands()`.

**Settings commands.** Some commands change *how* a mechanism behaves without taking control of it,
so they never interrupt a running command:
- `shooter.selectPreset(...)`, `shooter.selectAutoAim()` and the button-board trims;
- `superstructure.setForceAllowGatekeeperControl(...)`;
- `swerve.limitDriveSpeedWhile(...)`, which modifies the driver's driving rather than taking over
  the drivetrain.

This matches the old behavior, where changing a preset mid-shot didn't stop the shot.

**Applying outputs.** `ITestableSubsystem` has a new `applyOutputs()` method.
`Robot.robotPeriodic()` calls it for every subsystem right after `CommandScheduler.run()`. Read
sensors in `periodic()` (which runs before commands) and write motor outputs in `applyOutputs()`.
Without this, a goal set by a command wouldn't reach the motors until the next loop.

### Superstructure
No `periodic()` logic, no duplicate enums, no pass-through setters. Subsystems are passed into its
constructor. It provides:

- `shoot()`: aim and spin up, feed whenever `isReadyToFeed()`, cap drive speed in teleop in the
  alliance zone.
- `shootWhileAgitating(seconds)`: shoot while agitating the intake, then put the intake back out.
- `startShooting()` / `startShootingAfterInclineRises()` / `stopShooting()`: a shot that keeps
  running across auto steps.
- `waitForDucking()`: stop any held shot and wait until the incline is under the trench height.
- `isReadyToFeed()`: `shooter.isAimed() || forceAllowGatekeeperControl`, the single place the
  feed rule lives.

### Bindings
| Input | Action |
|---|---|
| Driver right trigger (hold) | `superstructure.shoot()` |
| Driver right bumper (hold) | `swerve.brake()` |
| Driver left trigger | press: intake out; release: stow |
| Driver A / LB / Y | preset close / middle / far |
| Driver X | auto aim |
| Driver POV left | mark pose estimate as inaccurate |
| Operator X / Y | force-allow gatekeeper off / on |
| Operator POV down | recalibrate turret |
| Button board | launch velocity, incline and turret trims |

### Autos and proxies
Named commands are registered through `registerNamedCommand(...)`, which wraps each in
`.asProxy()`. A PathPlanner auto is one command group, and a group requires every subsystem any of
its commands require, **for the whole auto**. Without the proxy:
- the auto would own the shooter, intake, etc. from start to finish, so their default commands
  couldn't run between steps;
- in `[DM] Center Depot`, `startShooting` scheduling a held shot would cancel the entire auto,
  because the auto's later `shootWithIntake` step makes it own the gatekeeper.

All existing named-command names are still registered, so the `.auto` files are unchanged.

### Behavior kept on purpose, worth reviewing
1. **The `shootWithIntake` names don't match their durations.** `shootWithIntake` runs 4 s,
   `shootWithIntake4s` 3 s, `shootWithIntake3s` 2 s. The durations the autos were tuned with were
   kept.
2. **The old auto shoot sequences had a wait that never waited.**
   `Commands.runOnce(() -> Commands.waitSeconds(1))` creates a wait command and discards it, so it
   never delayed anything. It was dropped.
3. **Force-allow is on by default** in both match periods, so feeding starts before the incline
   finishes rising, the same as before.

### Small differences from the old code
- `waitForDucking` now stops any held shot first. Before, it ducked the incline with the gatekeeper
  still open. No current auto combines the two.

### Tests
`src/test/java/com/team1816/season/CommandOwnershipTest.java` builds the real `RobotContainer` with
the `ztldr` config on simulated hardware (`new RobotFactory("ztldr")`) and runs the scheduler in
simulated time. It checks:
- defaults run when nothing else is;
- holding the right trigger shoots, and releasing returns to defaults;
- changing an aim preset doesn't interrupt a shot;
- the intake holds its last state after the trigger is released;
- a held shot in an auto shaped like `[DM] Center Depot` doesn't cancel the auto (this test fails
  if the `.asProxy()` is removed);
- `shootWithIntake` shoots while agitating, then puts the intake back out.

The robot is built once per test class, because its hardware (DIO ports, CAN devices) can only be
allocated once per JVM.

Building needs Java 17, e.g.
`JAVA_HOME=C:/Users/Public/wpilib/2025/jdk ./gradlew build --offline`.
`RobotFactoryTest.testDefaults` already failed before this refactor.

### Not yet done
- Not tried in the sim GUI or on the robot. Check: hold the right trigger to shoot, run
  `[DM] Center Depot`, and run a `shootWithIntake` auto.
- Zmule still has the old superstructure pattern.

---

## 6. How to add new behavior

**A new single-mechanism action.** Add a command to the subsystem built with `run(...)`,
`runOnce(...)` or `startEnd(...)` (so it requires the subsystem), and bind it directly:

```java
// In the subsystem
public Command eject() {
    return startEnd(() -> wantedState = State.EJECT, () -> wantedState = State.STOP).withName("Intake.eject");
}

// In RobotContainer.configureBindings()
operatorController.b().whileTrue(intake.eject());
```

**A new multi-mechanism action.** Add a method to `Superstructure` that combines subsystem
commands, and bind or register that:

```java
// Example only: ZTLDR has no climber subsystem yet.
public Command climb() {
    return Commands.deadline(
        climber.climbToL3(),                 // the group ends when the climb finishes
        shooter.idle(),                      // keep the shooter ducked meanwhile
        intake.setState(Intake.IntakeState.STOW)
    ).withName("Superstructure.climb");
}
```

**A setting that shouldn't interrupt anything.** Use `Commands.runOnce(...)` *without* the
subsystem (no requirement).

**A new auto named command.** Register it with `registerNamedCommand(name, command)` in
`RobotContainer.registerCommands()` so it is proxied.

**Rules of thumb**
- Read sensors in `periodic()`, write motor outputs in `applyOutputs()`.
- Give every command a `.withName(...)` so it shows up clearly in logs.
- If you need "when the button is released, go back to X", make X the default command instead of
  adding an `onFalse` binding.
- Don't create a command once and use it in two compositions. Call the factory method again.
