package frc.robot.drills;

import edu.wpi.first.math.geometry.Translation2d;

/** One attempt at a drill. Knows nothing about the simulator: it is told what happened each loop. */
public final class DrillRun {
  public static final double GATE_RADIUS = 0.55;
  public static final double DEFENDER_RADIUS = 0.45;
  private static final double ROBOT_RADIUS = 0.45;
  private static final double DEFENDER_SPEED = 2.8;
  private static final double DEFENDER_LEAD_SECONDS = 0.25;
  private static final double DEFENDER_STUN_SECONDS = 1.5;
  private static final double CONTACT_PENALTY = 2;
  private static final double DEFENDER_PENALTY = 3;

  /**
   * @param fuel balls collected since the robot booted
   * @param scored balls in the hub since the robot booted
   */
  public record Frame(
      Translation2d robot,
      Translation2d velocity,
      int fuel,
      int scored,
      boolean touching
  ) {}

  public final Drill drill;
  private int stage = 0;
  private int progress = 0;
  private double seconds = 0;
  private double penalty = 0;
  private boolean wasTouching = false;
  private int lastFuel = -1;
  private int lastScored = -1;
  private Translation2d defender;
  private double stunned = 1;

  public DrillRun(Drill drill) {
    this.drill = drill;
    if (drill == Drill.DEFENSE) {
      defender = new Translation2d(9.0, 4.0);
    }
  }

  /** Returns true when a new stage has just begun, including the first. */
  public boolean update(double dt, Frame frame) {
    boolean first = lastFuel < 0;
    int newFuel = first ? 0 : frame.fuel() - lastFuel;
    int newScored = first ? 0 : frame.scored() - lastScored;
    lastFuel = frame.fuel();
    lastScored = frame.scored();
    if (done()) {
      return false;
    }
    seconds += dt;

    // Gate drills are about clean driving. Ball drills involve leaning on things.
    if (drill.stages.get(stage) instanceof Drill.Stage.Gate && frame.touching() && !wasTouching) {
      penalty += CONTACT_PENALTY;
    }
    wasTouching = frame.touching();
    if (defender != null) {
      moveDefender(dt, frame);
    }

    boolean complete = false;
    Drill.Stage current = drill.stages.get(stage);
    if (current instanceof Drill.Stage.Gate gate) {
      complete = frame.robot().getDistance(gate.center()) <= GATE_RADIUS;
    } else if (current instanceof Drill.Stage.Collect collect) {
      progress += newFuel;
      complete = progress >= collect.count();
    } else if (current instanceof Drill.Stage.Score score) {
      if (frame.velocity().getNorm() >= score.minSpeed()) {
        progress += newScored;
      }
      complete = progress >= score.count();
    }
    if (complete) {
      stage++;
      progress = 0;
    }
    return first || (complete && !done());
  }

  private void moveDefender(double dt, Frame frame) {
    if (stunned > 0) {
      stunned -= dt;
      return;
    }
    Translation2d aim = frame.robot().plus(frame.velocity().times(DEFENDER_LEAD_SECONDS)).minus(defender);
    double step = DEFENDER_SPEED * dt;
    defender = defender.plus(aim.getNorm() <= step ? aim : aim.times(step / aim.getNorm()));
    if (defender.getDistance(frame.robot()) < DEFENDER_RADIUS + ROBOT_RADIUS) {
      penalty += DEFENDER_PENALTY;
      stunned = DEFENDER_STUN_SECONDS;
    }
  }

  public boolean done() {
    return stage >= drill.stages.size();
  }

  /** The stage being worked on, or null once finished. */
  public Drill.Stage stage() {
    return done() ? null : drill.stages.get(stage);
  }

  public String instruction() {
    Drill.Stage current = stage();
    if (current instanceof Drill.Stage.Collect collect) {
      return "Collect fuel: " + progress + " / " + collect.count();
    }
    if (current instanceof Drill.Stage.Score score) {
      return (score.minSpeed() > 0 ? "Score while moving: " : "Score in the hub: ") + progress + " / " + score.count();
    }
    return done() ? "Done" : "Gate " + (stage + 1) + " / " + drill.stages.size();
  }

  public double seconds() {
    return seconds;
  }

  public double penalty() {
    return penalty;
  }

  public Translation2d defender() {
    return defender;
  }
}
