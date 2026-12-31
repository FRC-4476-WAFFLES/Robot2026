package frc.robot.drills;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * The practice drills, all in blue-alliance field coordinates. {@code targetSeconds} is what the skill score is measured
 * against. They are starting guesses, so tighten them once drivers have real times.
 */
public enum Drill {
  SLALOM(
      "Slalom",
      "Precise driving",
      16,
      "Look at the gate after the one you're driving through.",
      pose(6.0, 4.0),
      gates(at(7.2, 5.8), at(8.4, 2.2), at(9.6, 5.8), at(10.8, 2.2), at(10.8, 5.8), at(8.4, 4.0), at(6.0, 4.0))),
  CROSSING(
      "Bump and trench",
      "Crossing the field",
      12,
      "Hit the bump square and fast. Line up early for the trench.",
      pose(2.5, 2.5),
      gates(at(7.0, 2.5), at(7.0, 7.4), at(2.5, 7.4), at(2.5, 2.5))),
  PICKUP(
      "Fuel pickup",
      "Intaking",
      15,
      "Hold left trigger and lead with the front of the robot.",
      pose(6.0, 4.0),
      List.of(new Stage.Collect(8, cluster(8.0, 4.0)))),
  SHOOT_ON_MOVE(
      "Shoot on the move",
      "Shooting while driving",
      15,
      "Hold right trigger and keep moving smoothly.",
      pose(2.0, 2.0),
      List.of(new Stage.Score(12, 0.75))),
  CYCLE(
      "Two cycles",
      "Cycling",
      40,
      "Plan the path back before the last ball is in.",
      pose(3.0, 2.5),
      List.of(new Stage.Collect(6, cluster(7.5, 2.5)), new Stage.Score(6, 0),
          new Stage.Collect(6, cluster(7.5, 5.5)), new Stage.Score(6, 0))),
  DEFENSE(
      "Dodge defense",
      "Beating defense",
      18,
      "Fake one way, then go the other. Spin off contact.",
      pose(6.0, 4.0),
      gates(at(10.8, 6.0), at(6.0, 2.0), at(10.8, 2.0), at(6.0, 6.0), at(10.8, 4.0))),
  PASSING(
      "Passing",
      "Feeding our side",
      20,
      "Hold right trigger in the middle of the field. Keep it held while you reposition.",
      pose(7.5, 2.0),
      List.of(new Stage.Pass(8), new Stage.Gate(at(7.5, 6.0)), new Stage.Pass(8)));

  /** One thing to get done before the next one starts. */
  public sealed interface Stage {
    record Gate(
        Translation2d center
    ) implements Stage {}

    /** Balls shot from the middle of the field that come down in your own alliance zone. */
    record Pass(
        int count
    ) implements Stage {}

    record Collect(
        int count,
        List<Translation2d> spawn
    ) implements Stage {}

    /** {@code minSpeed} in m/s: balls that land while the robot is slower than this don't count. */
    record Score(
        int count,
        double minSpeed
    ) implements Stage {}
  }

  public final String title;
  public final String skill;
  public final double targetSeconds;
  public final String tip;
  public final Pose2d start;
  public final List<Stage> stages;

  Drill(String title, String skill, double targetSeconds, String tip, Pose2d start, List<Stage> stages) {
    this.title = title;
    this.skill = skill;
    this.targetSeconds = targetSeconds;
    this.tip = tip;
    this.start = start;
    this.stages = stages;
  }

  private static Translation2d at(double x, double y) {
    return new Translation2d(x, y);
  }

  private static Pose2d pose(double x, double y) {
    return new Pose2d(x, y, Rotation2d.kZero);
  }

  private static List<Stage> gates(Translation2d... centers) {
    List<Stage> stages = new ArrayList<>();
    for (Translation2d center : centers) {
      stages.add(new Stage.Gate(center));
    }
    return stages;
  }

  /** Twelve balls, more than any stage asks for, because the robot pushes some away. */
  private static List<Translation2d> cluster(double x, double y) {
    List<Translation2d> balls = new ArrayList<>();
    for (int i = 0; i < 12; i++) {
      balls.add(new Translation2d(x + 0.3 * (i % 3), y + 0.3 * (i / 3 - 1.5)));
    }
    return balls;
  }
}
