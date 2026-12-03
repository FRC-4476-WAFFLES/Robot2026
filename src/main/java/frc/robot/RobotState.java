// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Centimeters;

import java.util.Optional;

import org.littletonrobotics.junction.AutoLogOutput;

import com.therekrab.autopilot.APConstraints;
import com.therekrab.autopilot.APProfile;
import com.therekrab.autopilot.Autopilot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.data.Constants;
import frc.robot.data.Constants.CodeConstants;
import frc.robot.data.Constants.CodeConstants.ManualOverrideTarget;
import frc.robot.data.Constants.Mode;
import frc.robot.subsystems.intake.Intake.ExpanderState;
import frc.robot.subsystems.shooter.ShotPlanner;
import frc.robot.utils.lib.BeachDetector;
import frc.robot.utils.vendor.HubShiftUtil;
import lombok.Getter;
import lombok.Setter;

public class RobotState {
  public static enum ShooterState {
    TARGET_PASS,
    TARGET_HUB,
    TARGET_TAG, // Look at tag after crossing bump
    RECOVER_POSE, // Vision and odometry disagree; hunt for a tag with the turret
    HANDLE_BEACHED,
    DISABLED
  }

  @AutoLogOutput(key = "RobotState/Shooter State")
  public ShooterState shooterState = ShooterState.TARGET_HUB;

  @AutoLogOutput(key = "RobotState/On Bump")
  public boolean onBump = false;

  @AutoLogOutput(key = "RobotState/Manual Mode")
  private boolean manualMode = false;

  @AutoLogOutput(key = "RobotState/Triggers Enabled")
  private boolean enabled = false;

  @AutoLogOutput(key = "RobotState/Autonomous Enabled")
  private boolean autonomousEnabled = false;

  @AutoLogOutput(key = "RobotState/Hub Enabled")
  private boolean hubEnabled = false;

  public enum AutoWinnerOverride {
    US,
    THEM,
    NONE
  }

  @AutoLogOutput(key = "RobotState/Auto Winner Override")
  private AutoWinnerOverride autoWinnerOverride = AutoWinnerOverride.NONE;

  @Getter
  @Setter
  @AutoLogOutput(key = "RobotState/Manual Target")
  private ManualOverrideTarget manualOverrideTarget = ManualOverrideTarget.FRONT_CLOSE;

  @Getter
  @Setter
  @AutoLogOutput(key = "Intake/Expander State")
  private ExpanderState expanderState = ExpanderState.STOWED;

  @Getter
  @Setter
  @AutoLogOutput(key = "RobotState/Shooting")
  private boolean isShooting = false;

  @Getter
  @Setter
  @AutoLogOutput(key = "RobotState/Intaking")
  private boolean isIntaking = false;

  @Getter
  @Setter
  @AutoLogOutput(key = "RobotState/Outtake Desired")
  private boolean outtakeDesired = false;

  @Getter
  @Setter
  @AutoLogOutput(key = "RobotState/Force Intake In")
  private boolean forceIntakeIn = false;

  @Getter
  @Setter
  @AutoLogOutput(key = "RobotState/Probably Done Shooting")
  private boolean probablyDoneShooting = false;

  @Getter
  @Setter
  @AutoLogOutput(key = "RobotState/Rumble Operator")
  private boolean rumbleOperator = false;
  /** How long the robot must be refusing to shoot before the driver is told. */
  private static final double HOLDING_FIRE_DEBOUNCE = 0.25;

  /*                       */
  /* Latency Compensation */
  /*                       */

  // Timestamps are in the timebase of Timer.getFPGATimestamp()
  private TimeInterpolatableBuffer<Pose2d> poseHistoryBuffer = TimeInterpolatableBuffer
      .createBuffer(CodeConstants.TELEMETRY_LOOKBACK_TIME);
  private TimeInterpolatableBuffer<Double> yawVelocityHistoryBuffer = TimeInterpolatableBuffer
      .createDoubleBuffer(CodeConstants.TELEMETRY_LOOKBACK_TIME);

  private TimeInterpolatableBuffer<Double> turretVelocityHistoryBuffer = TimeInterpolatableBuffer
      .createDoubleBuffer(CodeConstants.TELEMETRY_LOOKBACK_TIME);
  private TimeInterpolatableBuffer<Rotation2d> turretAngleBuffer = TimeInterpolatableBuffer
      .createBuffer(CodeConstants.TELEMETRY_LOOKBACK_TIME);

  private ChassisSpeeds latestChassisSpeeds = new ChassisSpeeds();
  private ChassisSpeeds latestFieldSpeeds = new ChassisSpeeds();
  private Pose2d latestPose = new Pose2d();
  private Translation2d latestAcceleration = new Translation2d();

  @Getter
  private double latestTilt = 0;

  /**
   * Which way "up" is, in the robot's own frame, straight off the gyro.
   *
   * <p>
   * Level is (0, 0, 1). Everything about aiming from a slope follows from this
   * one vector, and unlike the tilt magnitude it says which way the lean goes —
   * the difference between a shot that leaves too steep and one that leaves too
   * flat.
   */
  @Getter
  private Translation3d gravityVector = new Translation3d(0, 0, 1);

  /** Told by {@code Drive}, which is the only thing that reads the gyro. */
  public void setGravityVector(Translation3d gravity) {
    this.gravityVector = gravity;
  }

  private final BeachDetector beachDetector = new BeachDetector();
  private ChassisSpeeds autopilotCommandedSpeeds = new ChassisSpeeds();
  private double lastOdometryTimestamp = 0;

  @Getter
  private static double autopilotVelocityConstraint = CodeConstants.AUTO_MAX_SPEED;
  @Getter
  private static double autopilotAccelerationConstraint = CodeConstants.AUTO_MAX_ACCEL;
  @Getter
  private static double autopilotJerkConstraint = CodeConstants.AUTO_MAX_JERK;

  private static final APProfile autopilotProfile = new APProfile(new APConstraints(
      autopilotVelocityConstraint, autopilotAccelerationConstraint, autopilotJerkConstraint))
      .withErrorXY(CodeConstants.AUTO_POSITION_TOLERANCE_PRECISE)
      .withErrorTheta(CodeConstants.AUTO_ANGLE_TOLERANCE_PRECISE)
      .withBeelineRadius(Centimeters.of(8));

  private Autopilot autopilot = new Autopilot(autopilotProfile);

  public static void resetAutopilotConstraints() {
    setAutopilotConstraints(CodeConstants.AUTO_MAX_SPEED, CodeConstants.AUTO_MAX_ACCEL, CodeConstants.AUTO_MAX_JERK);
  }

  public static void setAutopilotMaxVelocity(double velocity) {
    setAutopilotConstraints(velocity, autopilotAccelerationConstraint, autopilotJerkConstraint);
  }

  public static void setAutopilotMaxJerk(double jerk) {
    setAutopilotConstraints(autopilotVelocityConstraint, autopilotAccelerationConstraint, jerk);
  }

  public static void setAutopilotMaxAcceleration(double acceleration) {
    setAutopilotConstraints(autopilotVelocityConstraint, acceleration, autopilotJerkConstraint);
  }

  /**
   * APConstraints is immutable from Autopilot 1.6 and precomputes its braking
   * curve, so a change means a new one. Only built when a value changes,
   * because DriveToPose sets these every loop.
   */
  private static void setAutopilotConstraints(double velocity, double acceleration, double jerk) {
    if (velocity == autopilotVelocityConstraint && acceleration == autopilotAccelerationConstraint
        && jerk == autopilotJerkConstraint) {
      return;
    }
    autopilotVelocityConstraint = velocity;
    autopilotAccelerationConstraint = acceleration;
    autopilotJerkConstraint = jerk;
    autopilotProfile.withConstraints(new APConstraints(velocity, acceleration, jerk));
  }

  public Autopilot autopilot() {
    return autopilot;
  }

  public Optional<Rotation2d> getTurretAngleTimestamp(double timestamp) {
    return turretAngleBuffer.getSample(timestamp);
  }

  public Optional<Double> getTurretVelocityTimestamp(double timestamp) {
    return turretVelocityHistoryBuffer.getSample(timestamp);
  }

  /**
   * Gets the robot pose at the given timestamp (FPGA timebase)
   */
  public Optional<Pose2d> getPoseAtTimestamp(double timestamp) {
    return poseHistoryBuffer.getSample(timestamp);
  }

  /**
   * Gets the robot yaw velocity at the given timestamp (FPGA timebase)
   */
  public Optional<Double> getYawVelocityAtTimestamp(double timestamp) {
    return yawVelocityHistoryBuffer.getSample(timestamp);
  }

  /**
   * Gets the robot velocity in robot space
   */
  public ChassisSpeeds getRobotVelocity() {
    return latestChassisSpeeds;
  }

  /**
   * Gets the robot velocity in field space
   */
  @AutoLogOutput(key = "RobotState/FieldVelocity")
  public ChassisSpeeds getFieldVelocity() {
    return latestFieldSpeeds;
  }

  @AutoLogOutput(key = "RobotState/FieldAccel")
  public Translation2d getFieldAcceleration() {
    return latestAcceleration;
  }

  /**
   * Returns the current odometry pose. Private to standardize all access through
   * RobotState
   */
  @AutoLogOutput(key = "RobotState/FieldPose")
  public Pose2d getPose() {
    return latestPose;
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  public boolean notMoving() {
    var vel = getRobotVelocity();
    return Math.abs(vel.vxMetersPerSecond) < 0.1 && Math.abs(vel.vyMetersPerSecond) < 0.1
        && Math.abs(vel.omegaRadiansPerSecond) < 0.1;
  }

  public boolean joysticksFree(double deadband) {
    return Math.abs(Controls.getDriveXRaw()) < deadband && Math.abs(Controls.getDriveYRaw()) < deadband
        && Math.abs(Controls.getDriveRotationRaw()) < deadband;
  }

  public boolean joysticksFree() {
    return joysticksFree(0.1);
  }

  // Called once in earlyPeriodic to update odometry state
  public void updateOdometry(double timestamp, Pose2d pose, ChassisSpeeds chassisSpeeds, double tilt) {
    // Less accurate than high hz odometry thread but probably good enough?
    poseHistoryBuffer.addSample(timestamp, pose);
    yawVelocityHistoryBuffer.addSample(timestamp, chassisSpeeds.omegaRadiansPerSecond);
    latestChassisSpeeds = chassisSpeeds;

    var newSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(latestChassisSpeeds, getRotation());

    latestAcceleration = new Translation2d(
        MathUtil.clamp(
            (newSpeeds.vxMetersPerSecond - latestFieldSpeeds.vxMetersPerSecond) / CodeConstants.PERIODIC_LOOP_TIME, -6,
            6),
        MathUtil.clamp(
            (newSpeeds.vyMetersPerSecond - latestFieldSpeeds.vyMetersPerSecond) / CodeConstants.PERIODIC_LOOP_TIME, -6,
            6)
    );
    latestFieldSpeeds = newSpeeds;
    latestPose = pose;

    latestTilt = tilt;
    if (Constants.getMode() == Mode.SIM) {
      if (onBump) {
        latestTilt = 16;
      }
    }

    // Notice if the wheels are turning and the robot is not going anywhere.
    // The pose passed in here is the vision-corrected estimate, which is what
    // makes this work at all -- see BeachDetector.
    beachDetector.update(
        timestamp,
        pose.getTranslation(),
        Math.hypot(newSpeeds.vxMetersPerSecond, newSpeeds.vyMetersPerSecond),
        Math.hypot(autopilotCommandedSpeeds.vxMetersPerSecond,
            autopilotCommandedSpeeds.vyMetersPerSecond),
        timestamp - lastOdometryTimestamp);
    lastOdometryTimestamp = timestamp;
  }

  /** True when the wheels are turning but the robot is going nowhere. */
  @AutoLogOutput(key = "RobotState/Beached")
  public boolean isBeached() {
    return beachDetector.isBeached();
  }

  /** Ground covered as a fraction of wheel travel, 1.0 when all is well. */
  @AutoLogOutput(key = "RobotState/Ground Ratio")
  public double getGroundRatio() {
    return beachDetector.getGroundRatio();
  }

  /** Records what the drivetrain has been asked for, so beaching can be judged. */
  public void setCommandedSpeeds(ChassisSpeeds speeds) {
    autopilotCommandedSpeeds = speeds;
  }

  public void updateTurret(double timestamp, Rotation2d position, double velocity) {
    turretAngleBuffer.addSample(timestamp, position);
    turretVelocityHistoryBuffer.addSample(timestamp, velocity);
  }

  public void updateEnabledState() {
    // Collect checks here once a loop since checking enabled has a mutex lock
    enabled = DriverStation.isEnabled();
    autonomousEnabled = DriverStation.isAutonomousEnabled();

    // checking this is kind of slow so aggregate
    // Hub shifts are a game rule and stay in force on a real robot. In
    // simulation they only make driving practice wait: replaying a sim session,
    // 52 % of the time the trigger was held and nothing happened was the hub
    // being closed, which is indistinguishable from a broken robot at the desk.
    hubEnabled = Constants.getMode() == Mode.SIM
        || !CodeConstants.LIMIT_TO_HUB_SHIFTS
        || HubShiftUtil.getShiftedShiftInfo(ShotPlanner.timeOfFlight()).active();
  }

  public ShooterState getShooterState() {
    return shooterState;
  }

  public void setShooterState(ShooterState state) {
    shooterState = state;
  }

  public void toggleManualMode() {
    manualMode = !manualMode;
    SmartDashboard.putBoolean("Manual", manualMode);
  }

  public boolean isManualMode() {
    return manualMode;
  }

  public boolean autonomousEnabled() {
    return autonomousEnabled;
  }

  public boolean robotEnabled() {
    return enabled;
  }

  public boolean hubEnabled() {
    return hubEnabled;
  }

  public AutoWinnerOverride autoWinnerOverride() {
    return autoWinnerOverride;
  }

  public void setAutoWinnerOverride(AutoWinnerOverride override) {
    autoWinnerOverride = override;
  }

  public Trigger normalMode() {
    return new Trigger(() -> !manualMode && robotEnabled());
  }

  public Trigger manualMode() {
    return new Trigger(() -> manualMode && robotEnabled());
  }

  public Trigger shooterDisabled() {
    return new Trigger(() -> shooterState == ShooterState.DISABLED).and(normalMode());
  }

  public Trigger shooterTargetPassing() {
    return new Trigger(() -> shooterState == ShooterState.TARGET_PASS).and(normalMode());
  }

  public Trigger shooterTargetTag() {
    return new Trigger(() -> shooterState == ShooterState.TARGET_TAG).and(normalMode());
  }

  public Trigger shooterTargetsHub() {
    return new Trigger(() -> shooterState == ShooterState.TARGET_HUB).and(normalMode());
  }

  /** The turret is hunting for a tag because the robot does not know where it is. */
  public Trigger shooterRecoverPose() {
    return new Trigger(() -> shooterState == ShooterState.RECOVER_POSE).and(normalMode());
  }

  public Trigger shooterHandleBeached() {
    return new Trigger(() -> shooterState == ShooterState.HANDLE_BEACHED).and(normalMode());
  }

  public Trigger canFire() {
    return shooterDisabled().negate()
        .and(normalMode())
        .and(() -> robotEnabled())
        .and(() -> RobotContainer.turret.atGoal())
        // A hub shot has to land in a goal, so it gets the tight distance-scaled
        // check. Passing aims at a region of floor and keeps the loose one. This
        // used to be the other way round: hub shots skipped the flywheel check
        // entirely, which is why the logs are full of hub shots fired 20 rps
        // slow and landing metres short.
        .and(() -> shooterState == ShooterState.TARGET_HUB
            ? RobotContainer.flywheel.atSetpoint()
            : RobotContainer.flywheel.atLooseSetpoint())
        // Shooting on the move swings the hood goal by several degrees between
        // loops, and the hood lags it; a ball fired mid-swing falls short.
        .and(() -> shooterState == ShooterState.TARGET_HUB ? RobotContainer.hood.atSetpoint() : true)
        .and(() -> shooterState == ShooterState.TARGET_HUB ? hubEnabled() : true);
  }

  public Trigger shouldFire() {
    return canFire().and(Controls.shootButton);
  }

  public Trigger shouldFireManual() {
    return Controls.shootButton.and(manualMode());
  }

  public Trigger shouldAgitate() {
    return new Trigger(() -> (isShooting && !isIntaking) || outtakeDesired);
  }

  public Trigger shouldIntake() {
    return new Trigger(() -> isIntaking);
  }

  public Trigger shouldOuttake() {
    return new Trigger(() -> !isIntaking && !isShooting && outtakeDesired);
  }

  public Trigger shouldStabilize() {
    return Controls.shootButton.and(() -> shooterState == ShooterState.TARGET_HUB);
  }

  public Trigger shouldRumbleTrigger() {
    return new Trigger(() -> rumbleOperator);
  }

  /**
   * True while the driver is asking to shoot and the robot is refusing.
   *
   * <p>
   * The readiness gate holds fire until the flywheel is close enough that the
   * shot should land, which past about 3.5 m means it is shut more often than it
   * is open. Without something to feel, that is indistinguishable from a broken
   * robot, and a driver who cannot tell the difference will keep pulling the
   * trigger rather than driving closer.
   *
   * <p>
   * Debounced so a gap of a few loops between shots does not buzz.
   */
  /**
   * True while the driver is asking to shoot at a hub that is not open.
   *
   * <p>
   * Distinct from {@link #holdingFire}, which is the flywheel not being ready.
   * This one is nothing to do with the robot: the shot is refused because the
   * game says the hub is shut, and no amount of waiting or driving closer will
   * change it until the shift comes round. The driver needs to know that is what
   * is happening rather than chasing a robot they think is broken.
   */
  public Trigger hubClosedWhileShooting() {
    return Controls.shootButton
        .and(() -> shooterState == ShooterState.TARGET_HUB)
        .and(() -> !hubEnabled)
        .and(() -> robotEnabled())
        .debounce(HOLDING_FIRE_DEBOUNCE);
  }

  public Trigger holdingFire() {
    return Controls.shootButton.and(canFire().negate()).and(normalMode())
        .and(() -> robotEnabled())
        .debounce(HOLDING_FIRE_DEBOUNCE);
  }
  // double expanderSetpoint = ExpanderPosition.STOWED.getDegrees();
  // if (expanderState == ExpanderState.EXTENDED) {
  // expanderSetpoint = ExpanderPosition.EXTENDED.getDegrees();
  // }

  public Trigger expanderStowed() {
    return new Trigger(() -> expanderState == ExpanderState.STOWED);
  }

  public Trigger expanderExtended() {
    return new Trigger(() -> expanderState == ExpanderState.EXTENDED);
  }

  public Trigger expanderIntaking() {
    return new Trigger(() -> expanderState == ExpanderState.INTAKING);
  }

  public Trigger expanderAgitating() {
    return new Trigger(
        () -> (expanderState == ExpanderState.FULLY_AGITATING
            || expanderState == ExpanderState.AGITATING
            || expanderState == ExpanderState.SMART_AGITATING));
  }
}
