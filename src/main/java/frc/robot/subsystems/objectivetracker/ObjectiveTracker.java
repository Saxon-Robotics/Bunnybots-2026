package frc.robot.subsystems.objectivetracker;

import static frc.robot.util.sim.HarvestHavocPantryLevel.CARROT_SIZE;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.gripper.Gripper;
import frc.robot.subsystems.trader.Trader;
import frc.robot.subsystems.vision.ObjectIO;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.util.AutoAlign;
import frc.robot.util.RobotUtil;
import frc.robot.util.sim.HarvestHavocPantryLevel;
import java.util.*;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

public class ObjectiveTracker extends SubsystemBase {
  public enum GamePiece {
    CARROT,
    CARROT_CAKE
  }

  private static final double NEAR_THRESHOLD = 0.6;
  // how far past the pantry's ends and off the scoring line a gripper release still counts
  private static final double PANTRY_SCORE_X_MARGIN = 0.3;
  private static final double PANTRY_SCORE_Y_TOLERANCE = 0.75;
  private static final double EXTENDED_CARROT_SIZE = CARROT_SIZE + 0.025;

  private static final double PANTRY_LEVEL_TOLERANCE = 0.15;
  private static final double PANTRY_DEPTH_TOLERANCE = 0.5;
  private static final double MAX_OBJ_DISTANCE = 7.5;

  private static final double OBJECT_HEIGHT = 0.152 / 2; // placeholder

  private static final int PANTRY_CONFIRMATIONS = 10;

  public static final int PANTRY_LEVEL_CAPACITY = 5;

  public static final int STOCKED_UP_PER_LEVEL = 3;

  public static final int CARROTS_PER_CAKE = 3;

  private static final double PANTRY_CANDIDATE_TIMEOUT = 1.0;

  private static final double PANTRY_MATCH_DISTANCE = CARROT_SIZE * 0.8;
  private static final double PANTRY_SAME_PIECE_DISTANCE = CARROT_SIZE / 2;
  private static final double PANTRY_X_BLEND = 0.2;
  private static final double PANTRY_STALE_IN_VIEW_SEC = 0.5;
  private static final double CAMERA_FOV_MARGIN_RAD = Math.toRadians(5.0);
  private static final double CAMERA_MIN_VIEW_DISTANCE = 0.3;
  private static final double CAMERA_MAX_VIEW_DISTANCE = 3.0;

  private static ObjectiveTracker instance;

  public static ObjectiveTracker getInstance() {
    if (instance == null) {
      throw new IllegalStateException("ObjectiveTracker has not been initialized");
    }
    return instance;
  }

  public static ObjectiveTracker initialize(
      Drive drive, Vision vision, Elevator elevator, Gripper gripper, Trader trader) {
    instance = new ObjectiveTracker(drive, vision, elevator, gripper, trader);
    return instance;
  }

  private static Translation2d getPantryCenter() {
    return RobotUtil.isRedAlliance()
        ? HarvestHavocPantryLevel.redPantry
        : HarvestHavocPantryLevel.bluePantry;
  }

  private static double getPieceZ(int level) {
    return HarvestHavocPantryLevel.heights[level].getZ() + OBJECT_HEIGHT;
  }

  /** Returns the pantry level a piece at this height is sitting on, or -1 if none. */
  private static int getPantryLevel(double z) {
    for (int level = 0; level < HarvestHavocPantryLevel.heights.length; level++) {
      if (Math.abs(z - getPieceZ(level)) < PANTRY_LEVEL_TOLERANCE) return level;
    }
    return -1;
  }

  private static double pickCloser(
      double bestX, double x, double robotX, double pantryMinX, double pantryMaxX) {
    if (x < pantryMinX || x > pantryMaxX) return bestX;
    if (Double.isNaN(bestX) || Math.abs(x - robotX) < Math.abs(bestX - robotX)) return x;
    return bestX;
  }

  // tracked subsystems
  private final Drive drive;
  private final Vision vision;
  private final Elevator elevator;
  private final Gripper gripper;
  private final Trader trader;

  @Getter private GamePiece gripperHeld;

  // x positions of each game piece in pantry
  private final List<List<PantryPiece>> pantry = new ArrayList<>(3);

  // pieces vision has seen in the pantry but not confirmed yet
  private final List<PantryCandidate> pantryCandidates = new ArrayList<>();

  private final int[] pantryCakes = new int[3];

  private double lastVisionUpdate = Double.NaN;

  @Getter private int ovenCarrots;
  @Getter private int cakesCollected;

  @Getter private int ovenCakes;

  private final Queue<GamePiece> traderPieces = new ArrayDeque<>(3);
  private static final double TRADER_COUNT_DEBOUNCE_SEC = 0.1;
  private int pendingTraderCount;
  private double pendingTraderCountSince;

  private int heldScoringIndex;

  private final int[] freeSlots = new int[3];

  @Getter @Setter private boolean collectingCake;

  private boolean freeSlotsForRed;

  private ObjectiveTracker(
      Drive drive, Vision vision, Elevator elevator, Gripper gripper, Trader trader) {
    this.drive = drive;
    this.vision = vision;
    this.elevator = elevator;
    this.gripper = gripper;
    this.trader = trader;

    for (int i = 0; i < 3; i++) {
      pantry.add(new ArrayList<>(5));
    }
    updateFreeSlots();

    // set up triggers
    new Trigger(gripper::isLoaded)
        .onTrue(
            Commands.runOnce(
                () -> {
                  gripperHeld = currentPickupType();
                  if (gripperHeld == GamePiece.CARROT_CAKE) cakesCollected++;
                }))
        .onFalse(
            Commands.runOnce(
                () -> {
                  int scoringIndex = heldScoringIndex;
                  if (scoringIndex > 0 && isNearPantry()) {
                    scorePantryPiece(
                        scoringIndex - 1,
                        drive.getPose().getX(),
                        gripperHeld == GamePiece.CARROT_CAKE);
                  }
                  gripperHeld = null;
                  heldScoringIndex = 0;
                }));
  }

  @Override
  public void periodic() {
    updatePantryFromVision();

    if (RobotUtil.isRedAlliance() != freeSlotsForRed) updateFreeSlots();

    if (gripper.isLoaded()) {
      heldScoringIndex = elevator.getSetpoint().scoringIndex;
    }

    updateTraderPieces();

    // full pantry logging can be commented out to preserve memory
    // and added back to view through log replay
    Logger.recordOutput("ObjectiveTracker/Pantry", getPantryPiecePoses(false));
    Logger.recordOutput("ObjectiveTracker/PantryStale", getPantryPiecePoses(true));
    Logger.recordOutput("ObjectiveTracker/TraderPieces", traderPieces.toArray(new GamePiece[0]));
    Logger.recordOutput("ObjectiveTracker/OvenCarrots", ovenCarrots);
    Logger.recordOutput("ObjectiveTracker/OvenCakes", ovenCakes);
    Logger.recordOutput("ObjectiveTracker/CakesCollected", cakesCollected);
    Logger.recordOutput("ObjectiveTracker/CakeReady", isCakeReady());
    Logger.recordOutput("ObjectiveTracker/PantryCakes", pantryCakes);
    Logger.recordOutput("ObjectiveTracker/FreeSlots", freeSlots);
    Logger.recordOutput("ObjectiveTracker/StockedUp", isStockedUp());
    Logger.recordOutput("ObjectiveTracker/BakedUp", isBakedUp());
  }

  public void reset() {
    for (List<PantryPiece> level : pantry) level.clear();
    pantryCandidates.clear();
    Arrays.fill(pantryCakes, 0);
    lastVisionUpdate = Double.NaN;
    ovenCarrots = 0;
    cakesCollected = 0;
    ovenCakes = 0;
    heldScoringIndex = 0;
    collectingCake = false;
    updateFreeSlots();

    traderPieces.clear();
    pendingTraderCount = trader.getNumGamePieces();
    pendingTraderCountSince = Timer.getTimestamp();
    for (int i = 0; i < pendingTraderCount; i++) {
      traderPieces.add(GamePiece.CARROT);
    }
    gripperHeld = gripper.isLoaded() ? GamePiece.CARROT : null;
  }

  private void updateTraderPieces() {
    double now = Timer.getTimestamp();
    int rawCount = trader.getNumGamePieces();
    if (rawCount != pendingTraderCount) {
      pendingTraderCount = rawCount;
      pendingTraderCountSince = now;
    }
    if (now - pendingTraderCountSince < TRADER_COUNT_DEBOUNCE_SEC) return;

    int diff = pendingTraderCount - traderPieces.size();
    if (diff == 0) return;
    if (diff < 0) {
      boolean nearOven = isNearOven();
      for (int i = 0; i < -diff; i++) {
        GamePiece piece = traderPieces.remove();
        if (!nearOven) continue;
        if (piece == GamePiece.CARROT_CAKE) {
          ovenCakes++;
        } else {
          ovenCarrots++;
        }
      }
    } else {
      GamePiece type = currentPickupType();
      for (int i = 0; i < diff; i++) {
        traderPieces.add(type);
        if (type == GamePiece.CARROT_CAKE) cakesCollected++;
      }
    }
  }

  /**
   * What a piece picked up right now is assumed to be: a cake if the robot is closer to the ramp
   * than to either depot, otherwise a carrot.
   */
  private GamePiece currentPickupType() {
    if (collectingCake) return GamePiece.CARROT_CAKE;
    boolean isRed = RobotUtil.isRedAlliance();
    Translation2d robot = drive.getPose().getTranslation();
    double rampDist =
        robot.getSquaredDistance(AutoAlign.Target.RAMP.getPose(isRed).getTranslation());
    double depotDist =
        Math.min(
            robot.getSquaredDistance(AutoAlign.Target.SIDE_DEPOT.getPose(isRed).getTranslation()),
            robot.getSquaredDistance(AutoAlign.Target.REAR_DEPOT.getPose(isRed).getTranslation()));
    return rampDist < depotDist ? GamePiece.CARROT_CAKE : GamePiece.CARROT;
  }

  private boolean isNearOven() {
    return drive
            .getPose()
            .getTranslation()
            .getSquaredDistance(
                AutoAlign.Target.OVEN.getPose(RobotUtil.isRedAlliance()).getTranslation())
        < NEAR_THRESHOLD;
  }

  private boolean isNearPantry() {
    Translation2d robot = drive.getPose().getTranslation();
    double scoringY = AutoAlign.Target.PANTRY.getPose(RobotUtil.isRedAlliance()).getY();
    return Math.abs(robot.getX() - getPantryCenter().getX())
            < HarvestHavocPantryLevel.PANTRY_HALF_WIDTH + PANTRY_SCORE_X_MARGIN
        && Math.abs(robot.getY() - scoringY) < PANTRY_SCORE_Y_TOLERANCE;
  }

  public boolean isTrackingRP() {
    return DriverStation.getMatchType() == DriverStation.MatchType.Qualification;
  }

  public boolean isCakeReady() {
    return ovenCarrots / CARROTS_PER_CAKE + ovenCakes > cakesCollected;
  }

  public void forfeitCake() {
    if (isCakeReady()) cakesCollected++;
  }

  /** rly basic rn just highest first but yeah */
  public Pose2d findPantryAlignPose(Pose2d robotPose) {
    Pose2d autoAlignPose = null;
    for (int i = 2; i >= 0; i--) {
      autoAlignPose = getPantryPose(i, robotPose);
      if (autoAlignPose != null) return autoAlignPose;
    }
    return AutoAlign.Target.PANTRY.getPose(RobotUtil.isRedAlliance());
  }

  /** Returns the open slot on a pantry level closest to the robot, or null if the level is full. */
  public Pose2d getPantryPose(int level, Pose2d robotPose) {
    double robotX = robotPose.getX();
    double pantryCenterX = getPantryCenter().getX();
    double pantryMinX = pantryCenterX - HarvestHavocPantryLevel.PANTRY_HALF_WIDTH;
    double pantryMaxX = pantryCenterX + HarvestHavocPantryLevel.PANTRY_HALF_WIDTH;

    List<PantryPiece> sorted = pantry.get(level);

    double bestX = Double.NaN;
    if (sorted.isEmpty()) {
      bestX =
          pickCloser(
              bestX, pantryMinX + EXTENDED_CARROT_SIZE - 0.05, robotX, pantryMinX, pantryMaxX);
    } else {
      bestX =
          pickCloser(bestX, sorted.get(0).x - EXTENDED_CARROT_SIZE, robotX, pantryMinX, pantryMaxX);
      bestX =
          pickCloser(
              bestX,
              sorted.get(sorted.size() - 1).x + EXTENDED_CARROT_SIZE,
              robotX,
              pantryMinX,
              pantryMaxX);
    }

    for (int i = 0; i < sorted.size() - 1; i++) {
      double left = sorted.get(i).x;
      double right = sorted.get(i + 1).x;

      if (right - left >= 2 * EXTENDED_CARROT_SIZE) {
        bestX = pickCloser(bestX, left + EXTENDED_CARROT_SIZE, robotX, pantryMinX, pantryMaxX);
        bestX = pickCloser(bestX, right - EXTENDED_CARROT_SIZE, robotX, pantryMinX, pantryMaxX);
      }
    }

    Pose2d pantryPose = AutoAlign.Target.PANTRY.getPose(RobotUtil.isRedAlliance());
    if (Double.isNaN(bestX)) return null;
    return new Pose2d(bestX, pantryPose.getY(), pantryPose.getRotation());
  }

  private static double clampToPantry(double x) {
    double pantryCenterX = getPantryCenter().getX();
    return MathUtil.clamp(
        x,
        pantryCenterX - HarvestHavocPantryLevel.PANTRY_HALF_WIDTH,
        pantryCenterX + HarvestHavocPantryLevel.PANTRY_HALF_WIDTH);
  }

  private void scorePantryPiece(int level, double x, boolean isCake) {
    double now = Timer.getTimestamp();
    double clampedX = clampToPantry(x);
    pantry.get(level).removeIf(piece -> Math.abs(piece.x - clampedX) < PANTRY_SAME_PIECE_DISTANCE);
    pantry.get(level).add(new PantryPiece(clampedX, isCake, now));
    onPantryChanged();
  }

  private void onPantryChanged() {
    for (int level = 0; level < pantry.size(); level++) {
      List<PantryPiece> pieces = pantry.get(level);
      pieces.sort(Comparator.comparingDouble(piece -> piece.x));
      int cakes = 0;
      for (PantryPiece piece : pieces) {
        if (piece.isCake) cakes++;
      }
      pantryCakes[level] = cakes;
    }
    updateFreeSlots();
  }

  private void updateFreeSlots() {
    freeSlotsForRed = RobotUtil.isRedAlliance();
    double pantryCenterX = getPantryCenter().getX();
    double pantryMinX = pantryCenterX - HarvestHavocPantryLevel.PANTRY_HALF_WIDTH;
    double pantryMaxX = pantryCenterX + HarvestHavocPantryLevel.PANTRY_HALF_WIDTH;
    for (int level = 0; level < 3; level++) {
      List<PantryPiece> sorted = pantry.get(level);
      int slots;
      if (sorted.isEmpty()) {
        double first = pantryMinX + EXTENDED_CARROT_SIZE - 0.05;
        slots = first > pantryMaxX ? 0 : (int) ((pantryMaxX - first) / EXTENDED_CARROT_SIZE) + 1;
      } else {
        slots = (int) ((sorted.get(0).x - pantryMinX) / EXTENDED_CARROT_SIZE);
        slots += (int) ((pantryMaxX - sorted.get(sorted.size() - 1).x) / EXTENDED_CARROT_SIZE);
        for (int i = 0; i < sorted.size() - 1; i++) {
          slots +=
              Math.max(
                  0, (int) ((sorted.get(i + 1).x - sorted.get(i).x) / EXTENDED_CARROT_SIZE) - 1);
        }
      }
      freeSlots[level] = Math.max(0, Math.min(slots, PANTRY_LEVEL_CAPACITY - sorted.size()));
    }
  }

  /** Adds game pieces that vision sees in our pantry so other people scoring works */
  private void updatePantryFromVision() {
    double now = Timer.getTimestamp();
    double dt = Double.isNaN(lastVisionUpdate) ? 0.0 : now - lastVisionUpdate;
    lastVisionUpdate = now;
    pantryCandidates.removeIf(candidate -> now - candidate.lastSeen > PANTRY_CANDIDATE_TIMEOUT);

    Pose2d robotPose = drive.getPose();
    Translation2d pantryCenter = getPantryCenter();
    Set<PantryCandidate> seenThisLoop = new HashSet<>();
    boolean changed = false;

    for (Pair<ObjectIO.ObjectObservationType, Pose3d> piece : vision.getGamePiecePoses(robotPose)) {
      ObjectIO.ObjectObservationType pieceType = piece.getFirst();
      Pose3d piecePose = piece.getSecond();
      if (Math.abs(piecePose.getY() - pantryCenter.getY()) > PANTRY_DEPTH_TOLERANCE) continue;

      double x = piecePose.getX();
      double dx = x - robotPose.getX();
      double dy = piecePose.getY() - robotPose.getY();
      if (Math.abs(x - pantryCenter.getX()) > HarvestHavocPantryLevel.PANTRY_HALF_WIDTH
          || dx * dx + dy * dy > MAX_OBJ_DISTANCE * MAX_OBJ_DISTANCE) continue;

      int level = getPantryLevel(piecePose.getZ());
      if (level < 0) continue;

      PantryPiece tracked = findNearestPiece(level, x, PANTRY_MATCH_DISTANCE);
      if (tracked != null) {
        if (tracked.lastSeen != now) {
          tracked.x = clampToPantry(tracked.x + PANTRY_X_BLEND * (x - tracked.x));
          tracked.isCake = pieceType == ObjectIO.ObjectObservationType.CARROT_CAKE;
          tracked.lastSeen = now;
          tracked.unseenInView = 0.0;
          changed = true;
        }
        continue;
      }

      PantryCandidate candidate = findPantryCandidate(level, x);
      if (candidate == null) {
        candidate = new PantryCandidate(level, x, pieceType, now);
        pantryCandidates.add(candidate);
      }
      if (seenThisLoop.add(candidate)) candidate.addSighting(x, now);
      if (candidate.sightings >= PANTRY_CONFIRMATIONS && confirmCandidate(candidate, now)) {
        pantryCandidates.remove(candidate);
        changed = true;
      }
    }

    updateUnseenInView(robotPose, now, dt);

    if (changed) onPantryChanged();
  }

  private boolean confirmCandidate(PantryCandidate candidate, double now) {
    List<PantryPiece> pieces = pantry.get(candidate.level);

    PantryPiece nearestUnseen = null;
    double nearestDist = Double.POSITIVE_INFINITY;
    PantryPiece stalest = null;
    boolean unseenInViewNow = false;
    for (PantryPiece piece : pieces) {
      double dist = Math.abs(piece.x - candidate.x);
      if (piece.lastSeen >= candidate.firstSeen) {
        if (dist < PANTRY_SAME_PIECE_DISTANCE) return true;
        continue;
      }
      if (dist < nearestDist) {
        nearestUnseen = piece;
        nearestDist = dist;
      }
      if (piece.unseenInView >= PANTRY_STALE_IN_VIEW_SEC) {
        if (stalest == null || piece.unseenInView > stalest.unseenInView) stalest = piece;
      } else if (piece.inView) {
        unseenInViewNow = true;
      }
    }

    PantryPiece moved;
    if (nearestDist < PANTRY_SAME_PIECE_DISTANCE) {
      moved = nearestUnseen;
    } else if (stalest != null) {
      moved = stalest;
    } else if (unseenInViewNow) {
      return false;
    } else {
      moved = hasPantrySlot(candidate.level) ? null : nearestUnseen;
    }

    if (moved != null) {
      moved.x = clampToPantry(candidate.x);
      moved.isCake = candidate.isCarrotCake;
      moved.lastSeen = now;
      moved.unseenInView = 0.0;
      return true;
    }

    if (!hasPantrySlot(candidate.level)) return false;
    pieces.add(new PantryPiece(clampToPantry(candidate.x), candidate.isCarrotCake, now));
    onPantryChanged();
    return true;
  }

  private void updateUnseenInView(Pose2d robotPose, double now, double dt) {
    Pose3d cameraPose =
        new Pose3d(robotPose)
            .plus(
                VisionConstants.odCamera0Offset(
                    elevator.getPositionRad() * ElevatorConstants.DRUM_RADIUS));
    Rotation3d cameraInverse = cameraPose.getRotation().unaryMinus();
    double y = getPantryCenter().getY();
    for (int level = 0; level < pantry.size(); level++) {
      double z = getPieceZ(level);
      for (PantryPiece piece : pantry.get(level)) {
        piece.inView = isInCameraView(cameraPose, cameraInverse, new Translation3d(piece.x, y, z));
        if (piece.inView && piece.lastSeen != now) piece.unseenInView += dt;
      }
    }
  }

  private static boolean isInCameraView(Pose3d camera, Rotation3d inverse, Translation3d point) {
    Translation3d rel = point.minus(camera.getTranslation()).rotateBy(inverse);
    double forward = rel.getX();
    if (forward < CAMERA_MIN_VIEW_DISTANCE || rel.getNorm() > CAMERA_MAX_VIEW_DISTANCE)
      return false;
    return Math.abs(Math.atan2(rel.getY(), forward))
            < VisionConstants.OD_CAMERA_0_HFOV_RAD / 2 - CAMERA_FOV_MARGIN_RAD
        && Math.abs(Math.atan2(rel.getZ(), forward))
            < VisionConstants.OD_CAMERA_0_VFOV_RAD / 2 - CAMERA_FOV_MARGIN_RAD;
  }

  private PantryPiece findNearestPiece(int level, double x, double maxDistance) {
    PantryPiece nearest = null;
    double nearestDist = maxDistance;
    for (PantryPiece piece : pantry.get(level)) {
      double dist = Math.abs(piece.x - x);
      if (dist < nearestDist) {
        nearest = piece;
        nearestDist = dist;
      }
    }
    return nearest;
  }

  private PantryCandidate findPantryCandidate(int level, double x) {
    for (PantryCandidate candidate : pantryCandidates) {
      if (candidate.level == level && Math.abs(candidate.x - x) < EXTENDED_CARROT_SIZE / 2) {
        return candidate;
      }
    }
    return null;
  }

  private Pose3d[] getPantryPiecePoses(boolean staleOnly) {
    double y = getPantryCenter().getY();
    List<Pose3d> pantryPoses = new ArrayList<>();
    for (int i = 0; i < pantry.size(); i++) {
      double z = HarvestHavocPantryLevel.heights[i].getZ();
      for (PantryPiece piece : pantry.get(i)) {
        if (staleOnly && piece.unseenInView < PANTRY_STALE_IN_VIEW_SEC) continue;
        pantryPoses.add(new Pose3d(piece.x, y, z, Rotation3d.kZero));
      }
    }
    return pantryPoses.toArray(new Pose3d[0]);
  }

  private static class PantryPiece {
    double x;
    boolean isCake;
    double lastSeen;
    double unseenInView;
    boolean inView;

    PantryPiece(double x, boolean isCake, double lastSeen) {
      this.x = x;
      this.isCake = isCake;
      this.lastSeen = lastSeen;
    }
  }

  private static class PantryCandidate {
    final int level;
    final boolean isCarrotCake;
    double x;
    final double firstSeen;
    int sightings;
    double lastSeen;

    PantryCandidate(
        int level, double x, ObjectIO.ObjectObservationType pieceType, double firstSeen) {
      this.level = level;
      this.x = x;
      this.isCarrotCake = pieceType == ObjectIO.ObjectObservationType.CARROT_CAKE;
      this.firstSeen = firstSeen;
    }

    void addSighting(double newX, double timestamp) {
      x = (x * sightings + newX) / (sightings + 1);
      sightings++;
      lastSeen = timestamp;
    }
  }

  public int getPantryCount(int level) {
    return pantry.get(level).size();
  }

  public boolean levelHasCake(int level) {
    return pantryCakes[level] > 0;
  }

  public boolean isStockedUp() {
    for (int level = 0; level < pantry.size(); level++) {
      if (getPantryCount(level) < STOCKED_UP_PER_LEVEL) return false;
    }
    return true;
  }

  public boolean isBakedUp() {
    for (int level = 0; level < pantry.size(); level++) {
      if (!levelHasCake(level)) return false;
    }
    return true;
  }

  public int getFreeSlots(int level) {
    return freeSlots[level];
  }

  public boolean hasPantrySlot(int level) {
    return freeSlots[level] > 0;
  }

  public boolean hasAnyPantrySlot() {
    return hasPantrySlot(0) || hasPantrySlot(1) || hasPantrySlot(2);
  }

  public boolean levelNeedsCake(int level) {
    return !levelHasCake(level) && hasPantrySlot(level);
  }

  public boolean levelNeedsStock(int level) {
    return getPantryCount(level) < STOCKED_UP_PER_LEVEL && hasPantrySlot(level);
  }

  public boolean levelOpenForCarrot(int level) {
    if (levelHasCake(level)) return hasPantrySlot(level);
    return freeSlots[level] > 1;
  }
}
