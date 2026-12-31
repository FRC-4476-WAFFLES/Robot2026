package frc.robot.drills;

import java.util.ArrayList;
import java.util.List;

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

  /** A robot further out than this is passing, not shooting at the hub. */
  private static final double PASSING_LINE_X = 5.2;

  /** How long one stage took, and the contact penalties picked up during it. */
  public record Split(
      double seconds,
      double penalty
  ) {}

  /**
   * Positions are as a blue driver sees them.
   *
   * @param fuel balls collected since the robot booted
   * @param scored balls in the hub since the robot booted
   * @param landed balls lying in your own alliance zone right now
   */
  public record Frame(
      Translation2d robot,
      Translation2d velocity,
      int fuel,
      int scored,
      int landed,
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
  private int lastLanded = 0;
  private double stageSeconds = 0;
  private double stagePenalty = 0;
  private final List<Split> splits = new ArrayList<>();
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
    int newLanded = first ? 0 : Math.max(0, frame.landed() - lastLanded);
    lastLanded = frame.landed();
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
    } else if (current instanceof Drill.Stage.Pass pass) {
      if (frame.robot().getX() > PASSING_LINE_X) {
        progress += newLanded;
      }
      complete = progress >= pass.count();
    }
    if (complete) {
      splits.add(new Split(seconds - stageSeconds, penalty - stagePenalty));
      stageSeconds = seconds;
      stagePenalty = penalty;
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
    if (current instanceof Drill.Stage.Pass pass) {
      return "Pass to your side: " + progress + " / " + pass.count();
    }
    if (done()) {
      return "Done";
    }
    return drill.stages.stream().allMatch(s -> s instanceof Drill.Stage.Gate)
        ? "Gate " + (stage + 1) + " / " + drill.stages.size()
        : "Drive to the green circle";
  }

  /** The finished stages, in order. */
  public List<Split> splits() {
    return List.copyOf(splits);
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
