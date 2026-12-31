package frc.robot.drills;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.math.geometry.Translation2d;

class DrillLogicTest {
  private static DrillRun.Frame frame(Translation2d at, Translation2d velocity, int fuel, int scored, boolean touch) {
    return new DrillRun.Frame(at, velocity, fuel, scored, touch);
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
      results.add("Sam", drill, drill == Drill.PICKUP ? drill.targetSeconds * 2 : drill.targetSeconds, 0);
    }
    results.add("Alex", Drill.SLALOM, 100, 0);
    DrillResults reloaded = new DrillResults(file);
    assertEquals(Drill.PICKUP, reloaded.suggest("Sam"));
    assertEquals(50, reloaded.skills("Sam").get(Drill.PICKUP.ordinal()).score());
    assertEquals("ab c", DrillResults.cleanName(" a,b\n c| "));
  }
}
