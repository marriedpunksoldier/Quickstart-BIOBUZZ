package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.RampControl;
import org.junit.Test;

/** Rule checks on the AUTO poses; they say nothing about whether the robot gets there. */
public class AutoBaseTest {

    private static final double W = Alliance.FIELD_SIZE;
    private static final double HALF = AutoBase.HALF_ROBOT;
    /** Raised CELL's opening from the field's middle line: CELL centre 9.42 + about 6.5 in outward. */
    private static final double OPENING_FROM_MIDDLE = 15.92;
    private static final Pose[] POSES = {
            AutoBase.START, AutoBase.SHOOT, AutoBase.SHOOT_AUDIENCE, AutoBase.FLOWER_APPROACH, AutoBase.FLOWER,
            AutoBase.PARK};

    @Test
    public void tipCountsOnlyOnceTheStartingDownCellStaysOnTop() {
        AutoBase.TipWatch w = new AutoBase.TipWatch();
        w.update(AutoBase.START_UP_CELL, 0.0);
        w.update(AutoBase.START_DOWN_CELL, 1.0);             // swinging past level
        w.update(-1, 1.2);                                   // tags lost mid-swing: keep the timer
        assertTrue(!w.tipped());
        w.update(AutoBase.START_DOWN_CELL, 1.0 + AutoBase.TIP_SETTLE_SEC);
        assertTrue(w.tipped());
        assertTrue(w.shootAudienceSide());
    }

    @Test
    public void bounceBackRestartsTheSettleTimer() {
        AutoBase.TipWatch w = new AutoBase.TipWatch();
        w.update(AutoBase.START_DOWN_CELL, 0.0);
        w.update(AutoBase.START_UP_CELL, 0.3);
        w.update(AutoBase.START_DOWN_CELL, 0.4);
        w.update(AutoBase.START_DOWN_CELL, 0.4 + AutoBase.TIP_SETTLE_SEC - 0.01);
        assertTrue(!w.tipped());
    }

    @Test
    public void startingCellStillUpMeansShootTheRearSideAgain() {
        AutoBase.TipWatch w = new AutoBase.TipWatch();
        w.update(AutoBase.START_UP_CELL, 5.0);
        assertTrue(!w.shootAudienceSide());
    }

    @Test
    public void noTagsAtAllAssumesTheTip() {
        // 4 POLLEN + the 3 NECTAR is past the calibrated 3 + 3 (setup guide section 12).
        assertTrue(new AutoBase.TipWatch().shootAudienceSide());
    }

    @Test
    public void startingUpCellIsIndexOneForBothAlliances() {
        // LimelightSubsystem cell 1: Blue 42-45 (rear), Red 34-37 (audience); both start up (setup guide section 11).
        assertEquals(1, AutoBase.START_UP_CELL);
        assertEquals(0, AutoBase.START_DOWN_CELL);
    }

    @Test
    public void audienceShotFacesTheOtherOpeningFromTheTestedRange() {
        assertFacesOpeningFromTestedRange(AutoBase.SHOOT_AUDIENCE, W / 2 - OPENING_FROM_MIDDLE);
    }

    @Test
    public void shotSpeedIsTheOneTestedAtThatRange() {
        assertEquals(3100, AutoBase.SHOT_RPM, 0);   // 12 of 12 from 46 in, 2026-12-28 (3000: 9 of 16)
    }

    @Test
    public void everyPoseKeepsTheWholeRobotOnOurSideAndInTheField() {
        for (Alliance a : Alliance.values()) {
            for (Pose blue : POSES) {
                Pose p = a.pose(blue);
                String msg = a + " " + p;
                // G402: Blue is columns D-F (x > W/2), Red A-C (x < W/2).
                if (a == Alliance.BLUE) assertTrue(msg, p.x() - HALF >= W / 2);
                else assertTrue(msg, p.x() + HALF <= W / 2);
                assertTrue(msg, p.x() - HALF >= 0 && p.x() + HALF <= W);
                assertTrue(msg, p.y() - HALF >= 0 && p.y() + HALF <= W);
            }
        }
    }

    @Test
    public void fireEndsWithTheKickerCommandedDown() {
        assertTrue(RampControl.volleyDone(AutoBase.FIRE_SEC));
        assertFalse(RampControl.kickerUp(true, AutoBase.FIRE_SEC));
    }

    @Test
    public void fireLastsUntilTheSlowestBall4HasLeft() {
        // 2.35 s in the robot logs of 2026-12-26 19:37, plus what the slow start of a feed adds to the kick delay (was 0.75)
        double slowestBall4Sec = 2.35 + RampControl.KICK_DELAY_SEC - 0.75;
        assertTrue(AutoBase.FIRE_SEC >= slowestBall4Sec + 0.5);
    }

    @Test
    public void startTouchesTheRearWall() {
        assertEquals(W, AutoBase.START.y() + HALF, 1e-9);  // G304: touching the perimeter wall
    }

    @Test
    public void parkOverlapsTheLoadingZoneWithoutTouchingTheWall() {
        double rightEdge = AutoBase.PARK.x() + HALF;
        assertTrue(rightEdge < W);        // Q21: on the wall at 0:00 loses LEAVE
        assertTrue(rightEdge > W - 11);   // zone is 11 in deep from the wall
        assertTrue(AutoBase.PARK.y() > 23.6 && AutoBase.PARK.y() < 47.2);  // tile F2
    }

    @Test
    public void shootPoseFacesTheOpeningFromTheTestedRange() {
        assertFacesOpeningFromTestedRange(AutoBase.SHOOT, W / 2 + OPENING_FROM_MIDDLE);
    }

    /** Within 2 in of the 46 in we tested, with the front pointing at the raised CELL's opening. */
    private static void assertFacesOpeningFromTestedRange(Pose s, double openingY) {
        double range = Math.hypot(AutoBase.CELL_X - s.x(), openingY - s.y());
        assertEquals("range " + range, 46, range, 2);
        Pose oneInchAhead = new Pose(s.x() + Math.cos(s.heading()), s.y() + Math.sin(s.heading()), 0);
        assertEquals(range - 1, Math.hypot(AutoBase.CELL_X - oneInchAhead.x(), openingY - oneInchAhead.y()), 1e-6);
    }
}
