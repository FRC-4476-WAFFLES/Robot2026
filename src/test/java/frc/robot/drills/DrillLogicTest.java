package frc.robot.drills;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.utils.vendor.FuelSim;

class DrillLogicTest {
  private static DrillRun.Frame frame(Translation2d at, Translation2d velocity, int fuel, int scored, boolean touch) {
    return new DrillRun.Frame(at, velocity, fuel, scored, 0, touch);
  }

  @Test
  void gatesMustBeTakenInOrderAndEachBumpIntoAWallCostsOnce() {
    DrillRun run = new DrillRun(Drill.CROSSING);
    Translation2d last = ((Drill.Stage.Gate) Drill.CROSSING.stages.get(3)).center();
    run.update(1, frame(last, Translation2d.kZero, 0, 0, true));
    run.update(1, frame(last, Translation2d.kZero, 0, 0, true));
    assertFalse(run.done());
    assertEquals(2, run.penalty());
    for (Drill.Stage stage : Drill.CROSSING.stages) {
      run.update(1, frame(((Drill.Stage.Gate) stage).center(), Translation2d.kZero, 0, 0, false));
    }
    assertTrue(run.done());
    assertEquals(6, run.seconds());
    assertEquals(4, run.splits().size());
    assertEquals(new DrillRun.Split(3, 2), run.splits().get(0));
    assertEquals(2, run.penalty(), "contact stays apart from the stage times");
  }

  @Test
  void onlyBallsLandingWhileYouAreOutInTheMiddleCountAsPasses() {
    DrillRun run = new DrillRun(Drill.PASSING);
    Translation2d home = new Translation2d(2, 2);
    Translation2d middle = new Translation2d(7.5, 2);
    run.update(1, new DrillRun.Frame(home, Translation2d.kZero, 0, 0, 0, false));
    run.update(1, new DrillRun.Frame(home, Translation2d.kZero, 0, 0, 20, false));
    run.update(1, new DrillRun.Frame(middle, Translation2d.kZero, 0, 0, 27, false));
    assertTrue(run.splits().isEmpty(), "only 7 were passed");
    run.update(1, new DrillRun.Frame(middle, Translation2d.kZero, 0, 0, 28, false));
    assertEquals(1, run.splits().size());
  }

  @Test
  void aBouncingPassCountsOnce() {
    FuelSim fuel = FuelSim.getInstance();
    fuel.clearFuel();
    DrillRun run = new DrillRun(Drill.PASSING);
    Translation2d middle = new Translation2d(7.5, 2);
    run.update(0.02, new DrillRun.Frame(middle, Translation2d.kZero, 0, 0, 0, false));
    fuel.spawnFuel(new Translation3d(2, 2, 1.5), Translation3d.kZero);
    for (int i = 0; i < 200; i++) {
      fuel.stepSim();
      run.update(0.02, new DrillRun.Frame(middle, Translation2d.kZero, 0, 0, DrillSim.landed(false), false));
    }
    fuel.clearFuel();
    assertTrue(run.instruction().contains(" 1 / "), run.instruction());
  }

  @Test
  void stageTimesCompareWithTheDriversBestAndSurviveAReload(@TempDir Path dir) throws Exception {
    Path file = dir.resolve("results.csv");
    Files.writeString(file, "Sam,CROSSING,9.0,0.0,2026-01-01T00:00:00Z\n");
    DrillResults results = new DrillResults(file);
    results.add("Sam", Drill.CROSSING, 10, 0,
        List.of(new DrillRun.Split(1, 0), new DrillRun.Split(2, 0), new DrillRun.Split(3, 0),
            new DrillRun.Split(4, 0)));
    results.add("Sam", Drill.CROSSING, 10, 2,
        List.of(new DrillRun.Split(2, 2), new DrillRun.Split(1, 0), new DrillRun.Split(3, 0),
            new DrillRun.Split(4, 0)));
    var last = new DrillResults(file).lastRun("Sam");
    assertEquals(new DrillResults.StageTime("1. gate", 2, 1, 2), last.stages().get(0));
    assertEquals(new DrillResults.StageTime("2. gate", 1, 1, 0), last.stages().get(1));
  }

  @Test
  void onlyBallsScoredWhileMovingCount() {
    DrillRun run = new DrillRun(Drill.SHOOT_ON_MOVE);
    Translation2d here = new Translation2d(2, 2);
    Translation2d moving = new Translation2d(1.5, 0);
    run.update(0.02, frame(here, moving, 0, 40, false));
    run.update(0.02, frame(here, Translation2d.kZero, 0, 60, false));
    assertFalse(run.done(), "standing still should not count");
    run.update(0.02, frame(here, moving, 0, 72, false));
    assertTrue(run.done(), "12 scored on the move, not counting the 40 from before the drill");
  }

  @Test
  void theDefenderCatchesARobotThatStandsStill() {
    DrillRun run = new DrillRun(Drill.DEFENSE);
    for (int i = 0; i < 200; i++) {
      run.update(0.02, frame(Drill.DEFENSE.start.getTranslation(), Translation2d.kZero, 0, 0, false));
    }
    assertTrue(run.penalty() > 0);
  }

  @Test
  void suggestsUntriedDrillsFirstThenTheWeakestAndKeepsResults(@TempDir Path dir) throws Exception {
    Path file = dir.resolve("results.csv");
    Files.writeString(file, "half a line\n");
    DrillResults results = new DrillResults(file);
    assertEquals(Drill.SLALOM, results.suggest("Sam"));
    for (Drill drill : Drill.values()) {
      results.add("Sam", drill, drill == Drill.PICKUP ? drill.targetSeconds * 2 : drill.targetSeconds, 0,
          List.of());
    }
    results.add("Alex", Drill.SLALOM, 100, 0, List.of());
    DrillResults reloaded = new DrillResults(file);
    assertEquals(Drill.PICKUP, reloaded.suggest("Sam"));
    assertEquals(50, reloaded.skills("Sam").get(Drill.PICKUP.ordinal()).score());
    assertEquals("ab c", DrillResults.cleanName(" a,b\n c| "));
  }
}
