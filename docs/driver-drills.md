# Driver drills

Timed drills for driving Leo at home. It's our real robot code running in the simulator, so the buttons do what they do on the robot. You need a laptop and an Xbox controller.

## Setup (once)

1. Install [WPILib 2026](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html).
2. Clone this repo.

## Every time

1. Open a terminal in the repo folder and run the two lines for your laptop. They point the build at the Java that came with WPILib. The first time takes a few minutes and needs internet.

   Windows (PowerShell):

   ```powershell
   $env:JAVA_HOME = "C:\Users\Public\wpilib\2026\jdk"
   .\gradlew.bat simulateJava -Pdrills "-Dorg.gradle.java.home=$env:JAVA_HOME"
   ```

   Mac or Linux:

   ```bash
   export JAVA_HOME="$HOME/wpilib/2026/jdk"
   ./gradlew simulateJava -Pdrills -Dorg.gradle.java.home="$JAVA_HOME"
   ```

2. When it's running, open http://localhost:5890 in Chrome or Edge.
3. Plug in the controller and press any button on it.
4. Type your name, pick the side you're playing and hit Start on a drill. Keep the tab in front or the robot stops.
5. Ctrl+C in the terminal when you're done.

The blue row in the table is what to practice next. Drills you haven't run come first, then your weakest one.

After a run, the page lists each stage: how long it took, your best at it, and any contact penalty on its own. The highlighted stage is where you lost the most time.

## Good to know

- There's no climb or tower drill, because the robot has no climber.

- Times are saved to `drill-results.csv` in the repo folder, per computer. It isn't committed, so copy it off if you want to compare drivers.
- The target times are guesses. Once we have real times, change them in [Drill.java](../src/main/java/frc/robot/drills/Drill.java).
- The sim shooter never runs out of fuel, so the shooting drills don't check that you picked any up.
- The sim is for learning paths and buttons. It won't feel exactly like the real robot, so still get real drive time.
