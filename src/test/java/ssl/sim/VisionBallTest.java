package ssl.sim;

import org.apache.commons.math3.geometry.euclidean.threed.Vector3D;
import org.junit.jupiter.api.Test;
import ssl.sim.core.FieldGeometry;
import ssl.sim.core.SimConfig;
import ssl.sim.core.World;
import ssl.sim.robot.Robot;
import ssl.sim.robot.RobotSpecs;
import ssl.sim.vision.Camera;

import static org.junit.jupiter.api.Assertions.*;

class VisionBallTest {
    private static World world() { return new World(new FieldGeometry(FieldGeometry.Division.A)); }

    /** Noise-free camera 6 m above the field centre. */
    private static Camera camera(boolean occlusion) {
        Camera c = new Camera(0, new Vector3D(0, 0, 6), 600, 1280, 1024, 0, 0, 6, 4.5);
        c.positionNoiseMm = 0;
        c.ballOcclusion = occlusion;
        return c;
    }

    private static void place(World w, double x, double y, double z) {
        w.ball().teleport(new Vector3D(x, y, z), Vector3D.ZERO, false);
    }

    @Test
    void groundBallIsReportedAtItsPosition() {
        World w = world();
        place(w, 2, 1, 0);
        var d = camera(false).capture(w, 0).balls().getFirst();
        assertEquals(2000, d.xMm(), 1e-6);
        assertEquals(1000, d.yMm(), 1e-6);
    }

    @Test
    void airborneBallIsProjectedOntoTheField() {
        World w = world();
        place(w, 2, 1, 1.5);
        var d = camera(false).capture(w, 0).balls().getFirst();
        double s = (6 - w.ball().radius()) / (6 - 1.5);
        assertEquals(2000 * s, d.xMm(), 1e-6);
        assertEquals(1000 * s, d.yMm(), 1e-6);
        assertEquals(0, d.z(), 0);
    }

    @Test
    void robotInTheLineOfSightHidesTheBall() {
        World w = world();
        RobotSpecs specs = new RobotSpecs();
        w.addRobot(Robot.Team.BLUE, 0, specs, 3, 0, Math.PI / 2);
        // just behind the robot as seen from the camera: the sight line crosses the robot below its top
        place(w, 3 + specs.radius + 0.03, 0, 0);
        assertTrue(camera(true).capture(w, 0).balls().isEmpty());
        assertFalse(camera(false).capture(w, 0).balls().isEmpty());
        // same distance on the camera's side, and far behind: visible
        place(w, 3 - specs.radius - 0.03, 0, 0);
        assertFalse(camera(true).capture(w, 0).balls().isEmpty());
        place(w, 3.6, 0, 0);
        assertFalse(camera(true).capture(w, 0).balls().isEmpty());
        // chipped above the robot: visible
        place(w, 3, 0, 0.5);
        assertFalse(camera(true).capture(w, 0).balls().isEmpty());
    }

    @Test
    void goalWallHidesTheBall() {
        World w = world();
        FieldGeometry f = w.field();
        // inside the goal, right behind the side wall as seen from a camera on the other side of it
        place(w, f.halfLength() + 0.1, f.goalWidth / 2 - 0.03, 0);
        Camera c = new Camera(0, new Vector3D(f.halfLength() + 0.1, 3, 6), 600, 1280, 1024, f.halfLength(), 0, 6, 4.5);
        c.ballOcclusion = true;
        assertTrue(c.capture(w, 0).balls().isEmpty());
    }

    @Test
    void onlyTheRealisticPresetHidesTheBall() {
        assertTrue(new SimConfig().cameras.ballOcclusion);
        for (String preset : new String[]{"None", "Friendly", "RC2021"}) {
            assertFalse(SimConfig.fromJson("{\"realism\":\"" + preset + "\"}").cameras.ballOcclusion, preset);
        }
    }
}
