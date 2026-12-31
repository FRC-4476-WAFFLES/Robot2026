package frc.robot.drills;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.file.Path;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import frc.robot.RobotContainer;
import frc.robot.SimHarness;
import frc.robot.utils.sim.SimField;
import frc.robot.utils.sim.SimRobot;
import frc.robot.utils.vendor.FuelSim;

/** The page's requests in, the real robot code driving, a saved time out. */
class DrillSimTest {
  private static final HttpClient HTTP = HttpClient.newHttpClient();

  private static String post(DrillSim sim, String path, String body) throws Exception {
    HttpRequest request = HttpRequest.newBuilder(URI.create("http://localhost:" + sim.port() + path))
        .header("X-Drills", "1").POST(HttpRequest.BodyPublishers.ofString(body)).build();
    return HTTP.send(request, HttpResponse.BodyHandlers.ofString()).body();
  }

  private static String get(DrillSim sim, String path) throws Exception {
    HttpRequest request = HttpRequest.newBuilder(URI.create("http://localhost:" + sim.port() + path)).build();
    return HTTP.send(request, HttpResponse.BodyHandlers.ofString()).body();
  }

  private static void run(DrillSim sim, String pad, double seconds) throws Exception {
    for (int i = 0; i < seconds * 50; i++) {
      post(sim, "/input", pad);
      SimHarness.step(1);
      sim.periodic();
    }
  }

  @Test
  void aControllerOnThePageDrivesTheRobotAndAFinishedDrillIsSaved(@TempDir Path dir) throws Exception {
    SimHarness.boot();
    SimField.setEnabled(true);
    frc.robot.utils.sim.SimShooter.setEnabled(true);
    DrillSim sim = new DrillSim(0, dir.resolve("results.csv"));
    String idle = "0,0,0,0,0,0;0;-1";
    String forward = "0,-1,0,0,0,0;0;-1";

    post(sim, "/command", "start|CROSSING|BLUE|Test Driver");
    run(sim, forward, 2);
    assertEquals(2.5, SimRobot.getPose().getX(), 0.1, "controls are locked during the countdown");
    run(sim, forward, 2);
    assertTrue(SimRobot.getPose().getX() > 4, "stick forward should drive up the field, at " + SimRobot.getPose());

    for (Drill.Stage stage : Drill.CROSSING.stages) {
      var center = ((Drill.Stage.Gate) stage).center();
      RobotContainer.drive.setPose(new edu.wpi.first.math.geometry.Pose2d(center, Drill.CROSSING.start.getRotation()));
      run(sim, idle, 0.1);
    }
    assertTrue(get(sim, "/results?driver=Test%20Driver").contains("\"drivers\":[\"Test Driver\"]"));
    assertTrue(get(sim, "/").contains("Driver drills"));
    assertTrue(get(sim, "/setup").contains("obstacles"));

    // Right trigger in the alliance zone scores, and A drops the intake, through
    // the robot's own bindings.
    post(sim, "/command", "start|SHOOT_ON_MOVE|BLUE|Test Driver");
    run(sim, idle, 3.2);
    run(sim, "0,0,0,1,0,0;0;-1", 4);
    assertTrue(post(sim, "/input", idle).matches(".*\"score\":[1-9].*"), "no balls scored");
    run(sim, "0,0,0,0,0,0;1;-1", 0.1);
    run(sim, idle, 1);
    assertTrue(post(sim, "/input", idle).contains("\"intakeOut\":true"));
    // The intake is still out, so driving into the pickup cluster collects from it.
    int before = RobotContainer.simState.getFuelCount();
    post(sim, "/command", "start|PICKUP|BLUE|Test Driver");
    run(sim, idle, 0.1);
    assertEquals(12, FuelSim.getInstance().getFuelPositions().size(), "balls show during the countdown");
    run(sim, idle, 3.1);
    run(sim, "0,-0.5,1,0,0,0;0;-1", 3);
    assertTrue(RobotContainer.simState.getFuelCount() > before, "nothing was picked up");
    // A later collect stage replaces the earlier pile.
    DrillSim.layOut(Drill.CYCLE.stages.get(0), false);
    DrillSim.layOut(Drill.CYCLE.stages.get(2), false);
    assertEquals(12, FuelSim.getInstance().getFuelPositions().size());
    assertTrue(FuelSim.getInstance().getFuelPositions().stream().allMatch(p -> p.getY() > 4));

    // Red starts at the far end, and pushing the stick away still drives away from
    // your own wall.
    post(sim, "/command", "start|CROSSING|RED|Test Driver");
    run(sim, idle, 3.2);
    double start = SimRobot.getPose().getX();
    assertTrue(start > 13, "red should start at the far end, at " + SimRobot.getPose());
    run(sim, forward, 1);
    assertTrue(SimRobot.getPose().getX() < start - 1, "at " + SimRobot.getPose());

    // Holding the right trigger in the middle of the field passes, on both sides.
    for (String side : new String[] { "BLUE", "RED" }) {
      post(sim, "/command", "start|PASSING|" + side + "|Test Driver");
      run(sim, idle, 3.2);
      run(sim, "0,0,0,1,0,0;0;-1", 8);
      String state = post(sim, "/input", idle);
      assertTrue(state.contains("Drive to the green circle"), side + " passes did not land: " + state);
    }
    sim.stop();
  }
}
