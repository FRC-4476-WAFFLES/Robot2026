package frc.robot.drills;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.time.Instant;
import java.util.ArrayList;
import java.util.List;

/** Every finished drill, one CSV line each, and what it says about a driver. */
public final class DrillResults {
  private static final int RECENT = 3;

  public record Result(
      String driver,
      Drill drill,
      double seconds,
      double penalty,
      String when
  ) {
    double total() {
      return seconds + penalty;
    }
  }

  /** {@code score} is 0 to 100, or null if the driver has never finished the drill. */
  public record Skill(
      String drill,
      String title,
      String skill,
      Integer score,
      Double best,
      List<Double> recent,
      String tip
  ) {}

  private final Path file;
  private final List<Result> results = new ArrayList<>();

  public DrillResults(Path file) {
    this.file = file;
    if (!Files.exists(file)) {
      return;
    }
    try {
      for (String line : Files.readAllLines(file, StandardCharsets.UTF_8)) {
        String[] f = line.split(",");
        try {
          results.add(new Result(f[0], Drill.valueOf(f[1]), Double.parseDouble(f[2]), Double.parseDouble(f[3]), f[4]));
        } catch (RuntimeException e) {
          System.err.println("Skipping unreadable drill result: " + line);
        }
      }
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  /** Names go into a CSV, so only letters, digits, spaces, dashes and underscores are kept. */
  public static String cleanName(String name) {
    String clean = name.replaceAll("[^\\p{L}\\p{N} _-]", "").strip();
    return clean.substring(0, Math.min(clean.length(), 24));
  }

  public synchronized void add(String driver, Drill drill, double seconds, double penalty) {
    Result result = new Result(driver, drill, seconds, penalty, Instant.now().toString());
    results.add(result);
    try {
      Files.writeString(file, driver + "," + drill.name() + "," + seconds + "," + penalty + "," + result.when() + "\n",
          StandardCharsets.UTF_8, StandardOpenOption.CREATE, StandardOpenOption.APPEND);
    } catch (IOException e) {
      System.err.println("Could not save the drill result: " + e);
    }
  }

  public synchronized List<String> drivers() {
    return results.stream().map(Result::driver).distinct().sorted().toList();
  }

  public synchronized List<Skill> skills(String driver) {
    List<Skill> skills = new ArrayList<>();
    for (Drill drill : Drill.values()) {
      List<Double> totals = results.stream()
          .filter(r -> r.driver().equals(driver) && r.drill() == drill)
          .map(Result::total)
          .toList();
      Integer score = null;
      Double best = null;
      List<Double> recent = totals.subList(Math.max(0, totals.size() - RECENT), totals.size());
      if (!totals.isEmpty()) {
        double average = recent.stream().mapToDouble(Double::doubleValue).average().orElseThrow();
        score = (int) Math.round(100 * Math.min(1, drill.targetSeconds / average));
        best = totals.stream().mapToDouble(Double::doubleValue).min().orElseThrow();
      }
      skills.add(new Skill(drill.name(), drill.title, drill.skill, score, best, recent, drill.tip));
    }
    return skills;
  }

  /** The first drill never tried, otherwise the weakest one. */
  public synchronized Drill suggest(String driver) {
    Skill weakest = null;
    for (Skill skill : skills(driver)) {
      if (skill.score() == null) {
        return Drill.valueOf(skill.drill());
      }
      if (weakest == null || skill.score() < weakest.score()) {
        weakest = skill;
      }
    }
    return Drill.valueOf(weakest.drill());
  }
}
