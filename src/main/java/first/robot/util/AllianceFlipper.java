package first.robot.util;

import java.util.Optional;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;

/** Flips field positions from red to blue based on driver station alliance. Positions are written for red by default. */
public final class AllianceFlipper {
  private AllianceFlipper() {}

  // Placeholder field size in meters, set these to the 2027 field.
  public static final double FIELD_LENGTH = 16.54;
  public static final double FIELD_WIDTH = 8.07;

  /** Set to true to enable flipping based on driver station alliance; false to never flip. */
  public static boolean flipEnabled = true;

  /** Returns true only when the driver station reports the red alliance. */
  public static boolean isRed() {
    Optional<Alliance> alliance = MatchState.getAlliance();
    return alliance.isPresent() && alliance.get() == Alliance.RED;
  }

  /** Returns x unchanged on red, flipped on blue when enabled. */
  public static double flipX(double x) {
    return flipEnabled && !isRed() ? FIELD_LENGTH - x : x;
  }

  /** Returns y unchanged on red, flipped on blue when enabled. */
  public static double flipY(double y) {
    return flipEnabled && !isRed() ? FIELD_WIDTH - y : y;
  }
} // BUILT FOR RED BY DEFAULT, FLIPS FOR BLUE WHEN ENABLED

