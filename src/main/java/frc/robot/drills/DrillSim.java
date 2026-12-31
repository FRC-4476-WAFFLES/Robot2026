package frc.robot.drills;

import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;

import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.pathplanner.lib.util.FlippingUtil;
import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.RobotContainer;
import frc.robot.data.FieldConstants;
import frc.robot.utils.sim.SimField;
import frc.robot.utils.sim.SimRobot;
import frc.robot.utils.sim.SimShooter;
import frc.robot.utils.vendor.FuelSim;

/**
 * Runs driver drills inside the simulator. A web page on this computer reads the gamepad and draws the field; its input
 * goes into the simulated driver station, so the robot's own bindings do the rest.
 *
 * <p>
 * Simulation only. {@code Robot.simulationInit} is the one caller, and it never runs on the real robot.
 */
public final class DrillSim {
  private static final double COUNTDOWN_SECONDS = 3;
  private static final double GIVE_UP_SECONDS = 180;
  /** With no word from the page for this long, let go of everything and disable. */
  private static final double INPUT_TIMEOUT_SECONDS = 1.5;
  private static final ObjectMapper JSON = new ObjectMapper();

  private record Pad(
      double[] axes,
      int buttons,
      int pov
  ) {}

  private static final Pad RELEASED = new Pad(new double[6], 0, -1);

  private final DrillResults results;
  private final HttpServer server;
  private final ConcurrentLinkedQueue<String> commands = new ConcurrentLinkedQueue<>();
  private volatile List<Pad> pads = List.of();
  private volatile boolean heard = false;
  private volatile String state = "{}";

  private double lastHeard = Double.NEGATIVE_INFINITY;
  private double lastLoop = Timer.getTimestamp();
  private DrillRun run;
  private String driver = "";
  private String message = "";
  private double countdown;
  /** Which side is being practised. Drills are written for blue and turned round for red. */
  private boolean red = false;

  public static DrillSim start(int port) {
    return new DrillSim(port, Filesystem.getOperatingDirectory().toPath().resolve("drill-results.csv"));
  }

  DrillSim(int port, Path resultsFile) {
    results = new DrillResults(resultsFile);
    try {
      server = HttpServer.create(new InetSocketAddress(InetAddress.getLoopbackAddress(), port), 0);
    } catch (IOException e) {
      throw new UncheckedIOException("Port " + port + " is taken. Is another sim still running?", e);
    }
    server.createContext("/", this::handle);
    server.start();
    for (int joystick = 0; joystick < 2; joystick++) {
      DriverStationSim.setJoystickIsXbox(joystick, true);
      DriverStationSim.setJoystickAxisCount(joystick, 6);
      DriverStationSim.setJoystickButtonCount(joystick, 10);
      DriverStationSim.setJoystickPOVCount(joystick, 1);
    }
    System.out.println("Driver drills: open http://localhost:" + port() + " in Chrome or Edge");
  }

  int port() {
    return server.getAddress().getPort();
  }

  void stop() {
    server.stop(0);
    SimShooter.setPruneStopped(true);
  }

  /** Call once a loop, after the simulated field has moved. */
  public void periodic() {
    double now = Timer.getTimestamp();
    // Capped so a stall (or the first loop) cannot eat the countdown.
    double dt = Math.min(now - lastLoop, 0.1);
    lastLoop = now;
    if (heard) {
      heard = false;
      lastHeard = now;
    }
    boolean connected = now - lastHeard < INPUT_TIMEOUT_SECONDS;

    for (String command; (command = commands.poll()) != null;) {
      handleCommand(command);
    }
    if (run != null && !connected) {
      run = null;
      message = "Stopped: lost the page. Keep its tab in front.";
    }
    if (run != null) {
      advance(dt);
    }
    // A run's balls lie still until picked up, so they are only swept between runs.
    SimShooter.setPruneStopped(run == null);

    // Controls stay released during the countdown, so nobody gets a head start.
    boolean locked = !connected || (run != null && countdown > 0);
    List<Pad> current = pads;
    for (int joystick = 0; joystick < 2; joystick++) {
      apply(joystick, locked || joystick >= current.size() ? RELEASED : current.get(joystick));
    }
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
    DriverStationSim.setEnabled(connected);
    DriverStationSim.notifyNewData();

    state = snapshot(connected);
  }

  private void advance(double dt) {
    if (countdown > 0) {
      countdown -= dt;
      return;
    }
    Translation2d velocity = SimRobot.getVelocity();
    DrillRun.Frame frame = new DrillRun.Frame(side(SimRobot.getPose().getTranslation()),
        red ? velocity.unaryMinus() : velocity, RobotContainer.simState.getFuelCount(), hub().getScore(), landed(red),
        SimField.isTouching());
    if (run.update(dt, frame)) {
      layOut(run.stage(), red);
    }
    if (run.done()) {
      results.add(driver, run.drill, run.seconds(), run.penalty(), run.splits());
      message = String.format("%s: %.2f s", run.drill.title, run.seconds() + run.penalty());
      run = null;
    } else if (run.seconds() > GIVE_UP_SECONDS) {
      message = "Stopped after 3 minutes. Not saved.";
      run = null;
    }
  }

  /** Puts down a collect stage's balls, sweeping up the last pile so it can't count again. */
  static void layOut(Drill.Stage stage, boolean red) {
    if (stage instanceof Drill.Stage.Collect collect) {
      FuelSim.getInstance().clearFuel();
      for (Translation2d spot : collect.spawn()) {
        Translation2d ball = red ? FlippingUtil.flipFieldPosition(spot) : spot;
        FuelSim.getInstance().spawnFuel(new Translation3d(ball.getX(), ball.getY(), 0.075), Translation3d.kZero);
      }
    }
  }

  /** Turns a position round for red, either way. */
  private Translation2d side(Translation2d position) {
    return red ? FlippingUtil.flipFieldPosition(position) : position;
  }

  private FuelSim.Hub hub() {
    return red ? FuelSim.Hub.RED_HUB : FuelSim.Hub.BLUE_HUB;
  }

  /** Balls in your own alliance zone at any height, so a bounce is not a new arrival. */
  static int landed(boolean red) {
    return (int) FuelSim.getInstance().getFuelPositions().stream()
        .map(Translation3d::toTranslation2d)
        .filter(p -> (red ? FlippingUtil.flipFieldPosition(p) : p).getX() < FieldConstants.LinesVertical.allianceZone)
        .count();
  }

  /** {@code start|DRILL|BLUE or RED|driver name}, or {@code stop}. */
  private void handleCommand(String command) {
    String[] parts = command.split("\\|", 4);
    if (parts[0].equals("stop")) {
      run = null;
      message = "Stopped. Not saved.";
      return;
    }
    String name = parts.length == 4 ? DrillResults.cleanName(parts[3]) : "";
    if (!parts[0].equals("start") || name.isEmpty()) {
      message = "Type your name first.";
      return;
    }
    Drill drill;
    try {
      drill = Drill.valueOf(parts[1]);
    } catch (IllegalArgumentException e) {
      return;
    }
    driver = name;
    red = parts[2].equals("RED");
    run = new DrillRun(drill);
    countdown = COUNTDOWN_SECONDS;
    message = "";
    FuelSim.getInstance().clearFuel();
    layOut(run.stage(), red);
    RobotContainer.drive.setPose(red ? FlippingUtil.flipFieldPose(drill.start) : drill.start);
  }

  private static void apply(int joystick, Pad pad) {
    for (int axis = 0; axis < 6; axis++) {
      DriverStationSim.setJoystickAxis(joystick, axis, pad.axes()[axis]);
    }
    DriverStationSim.setJoystickButtons(joystick, pad.buttons());
    DriverStationSim.setJoystickPOV(joystick, 0, pad.pov());
  }

  /** One line per gamepad: {@code lx,ly,lt,rt,rx,ry;buttonBits;pov}. */
  private static List<Pad> parsePads(String body) {
    List<Pad> parsed = new ArrayList<>();
    for (String line : body.split("\n")) {
      if (line.isBlank()) {
        continue;
      }
      String[] fields = line.split(";");
      String[] values = fields[0].split(",");
      double[] axes = new double[6];
      for (int i = 0; i < 6; i++) {
        axes[i] = Math.max(-1, Math.min(1, Double.parseDouble(values[i])));
      }
      parsed.add(new Pad(axes, Integer.parseInt(fields[1]), Integer.parseInt(fields[2].strip())));
    }
    return parsed;
  }

  private String snapshot(boolean connected) {
    Pose2d pose = SimRobot.getPose();
    Map<String, Object> out = new LinkedHashMap<>();
    out.put("robot", new double[] { pose.getX(), pose.getY(), pose.getRotation().getRadians() });
    out.put("intakeOut", !RobotContainer.state.getExpanderState().name().equals("STOWED"));
    out.put("balls", FuelSim.getInstance().getFuelPositions().stream()
        .map(p -> new double[] { p.getX(), p.getY() }).toList());
    out.put("score", hub().getScore());
    out.put("red", red);
    out.put("connected", connected);
    out.put("message", message);
    if (run != null) {
      out.put("drill", run.drill.name());
      out.put("countdown", Math.max(0, countdown));
      out.put("time", run.seconds());
      out.put("penalty", run.penalty());
      out.put("instruction", run.instruction());
      if (run.stage() instanceof Drill.Stage.Gate gate) {
        Translation2d center = side(gate.center());
        out.put("gate", new double[] { center.getX(), center.getY(), DrillRun.GATE_RADIUS });
      }
      if (run.defender() != null) {
        Translation2d defender = side(run.defender());
        out.put("defender", new double[] { defender.getX(), defender.getY(), DrillRun.DEFENDER_RADIUS });
      }
    }
    return toJson(out);
  }

  private static String toJson(Object value) {
    try {
      return JSON.writeValueAsString(value);
    } catch (JsonProcessingException e) {
      throw new IllegalStateException(e);
    }
  }

  /** Runs on the server's thread, so it only queues work and reads finished strings. */
  private void handle(HttpExchange exchange) throws IOException {
    try (exchange) {
      String path = exchange.getRequestURI().getPath();
      if (exchange.getRequestMethod().equals("POST")) {
        // Another website open in the same browser cannot set this header, so it cannot
        // drive the sim.
        if (exchange.getRequestHeaders().getFirst("X-Drills") == null) {
          exchange.sendResponseHeaders(403, -1);
          return;
        }
        String body = new String(exchange.getRequestBody().readNBytes(2000), StandardCharsets.UTF_8);
        if (path.equals("/input")) {
          try {
            pads = parsePads(body);
            heard = true;
          } catch (RuntimeException e) {
            exchange.sendResponseHeaders(400, -1);
            return;
          }
          send(exchange, "application/json", state);
        } else {
          commands.add(body);
          send(exchange, "text/plain", "ok");
        }
      } else if (path.equals("/")) {
        try (InputStream page = DrillSim.class.getResourceAsStream("/drills/index.html")) {
          send(exchange, "text/html; charset=utf-8", new String(page.readAllBytes(), StandardCharsets.UTF_8));
        }
      } else if (path.equals("/setup")) {
        send(exchange, "application/json", setup());
      } else if (path.equals("/results")) {
        String query = exchange.getRequestURI().getQuery();
        String name = query == null ? "" : DrillResults.cleanName(query.replaceFirst("^driver=", ""));
        send(exchange, "application/json", resultsJson(name));
      } else {
        exchange.sendResponseHeaders(404, -1);
      }
    }
  }

  private String resultsJson(String name) {
    Map<String, Object> out = new LinkedHashMap<>();
    out.put("drivers", results.drivers());
    out.put("skills", results.skills(name));
    out.put("lastRun", results.lastRun(name));
    out.put("suggest", results.suggest(name).name());
    return toJson(out);
  }

  private static String setup() {
    Map<String, Object> out = new LinkedHashMap<>();
    out.put("length", FieldConstants.fieldLength);
    out.put("width", FieldConstants.fieldWidth);
    out.put("obstacles", SimField.getObstacleBoxes());
    out.put("bumps", SimField.getBumpBoxes());
    return toJson(out);
  }

  private static void send(HttpExchange exchange, String type, String body) throws IOException {
    byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
    exchange.getResponseHeaders().set("Content-Type", type);
    exchange.sendResponseHeaders(200, bytes.length);
    exchange.getResponseBody().write(bytes);
  }
}
