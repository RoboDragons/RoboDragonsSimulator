package ssl.sim.robot;

import org.apache.commons.math3.geometry.euclidean.threed.Vector3D;
import org.apache.commons.math3.geometry.euclidean.twod.Vector2D;
import ssl.sim.ball.Ball;
import ssl.sim.ball.BallContacts;

/**
 * Dribbler device: a rubber-coated roller (cylinder along the robot's y axis) driven by its own DC motor at a constant
 * voltage (the speed drops under load, the torque rises). A positive speed spins the roller so that its front surface moves downward, which
 * imparts backspin on the ball and pulls it towards the robot (the ground friction acting on the
 * backspinning ball does the rest).
 * <p>
 * Physics modelled per step:
 * <ul>
 *   <li>roller/ball penalty contact (spring-damper) in the plane perpendicular to the roller axis,</li>
 *   <li>Coulomb friction on the full 3D slip velocity of the contact point, which includes the ball's spin,
 *       the roller surface speed and the robot's own motion,</li>
 *   <li>equal and opposite force on the robot (force and yaw torque) and friction load torque on the
 *       roller motor (speed droop under load).</li>
 * </ul>
 */
public class Dribbler implements RobotComponent {
    public BallContacts.Material rubber;

    private static final boolean DEBUG_SINK = Boolean.getBoolean("sim.debugSink");
    private final DCMotor motor;
    private final RobotSpecs specs;
    private final double radius, nominalAxisX, nominalAxisZ, halfLength;
    // hinged damper: roller axis relative to the hinge at rest (x forward, z up) and its length; armLength 0 = straight slide
    private final double armX, armZ, armLength;
    private boolean sinking;
    private double lastContactTime = -1;
    private static final double SINK_RELEASE_TIME = 0.1; // [s] without ball contact before the roller holds rigidly again // the roller is free to sink back (rollerSinkSpeed > 0: only after a hard hit)
    private double slide, slideVel; // retraction of the roller from its nominal position along its path (arc length) [m], [m/s]
    private double omega;       // roller angular velocity about the robot's +y axis [rad/s]
    private double targetRpm;
    private boolean contact;
    private double contactNormalForce;
    private double axialForce; // ball -> roller force along the robot's x axis, rearward positive [N]
    private final double rollerInertia;

    public Dribbler(RobotSpecs s) {
        this.radius = s.rollerRadius;
        this.specs = s;
        this.rubber = s.dribblerMaterial;
        this.nominalAxisX = s.rollerAxisX();
        this.nominalAxisZ = s.rollerAxisZ();
        this.armX = s.rollerPivotDepth > 0 ? -s.rollerPivotX : 0;
        this.armZ = s.rollerPivotDepth > 0 ? s.rollerPivotDepth : 0;
        this.armLength = Math.hypot(armX, armZ);
        this.halfLength = s.rollerHalfLength;
        DCMotor base = DCMotor.dribblerMotor();
        this.motor = new DCMotor(s.dribblerMotorKt, s.dribblerMotorResistance, base.maxVoltage, s.dribblerMotorMaxCurrent,
                base.rotorInertia, base.viscousFriction);
        this.rollerInertia = s.rollerInertia;
    }

    public double targetRpm() { return targetRpm; }
    public void setTargetRpm(double rpm) { this.targetRpm = Math.max(0, rpm); }
    public double rollerSpeedRpm() { return omega * 60 / (2 * Math.PI); }
    public double rollerAngularVelocity() { return omega; }
    public boolean hasBallContact() { return contact; }
    public double contactNormalForce() { return contactNormalForce; }
    /** Ball -> roller force along the robot's x axis in the last step, rearward positive [N]. */
    public double axialForce() { return axialForce; }
    public double rollerRadius() { return radius; }
    /** Current x of the roller axis (moves when the damper is active). */
    public double axisX() { return axisX(slide); }
    public double slide() { return slide; }
    /** Current height of the roller axis (drops slightly while a hinged roller swings back). */
    public double axisZ() { return axisZ(slide); }

    private double axisX(double s) {
        if (armLength <= 0) return nominalAxisX - s;
        double p = s / armLength;
        return nominalAxisX - armX + armX * Math.cos(p) - armZ * Math.sin(p);
    }

    private double axisZ(double s) {
        if (armLength <= 0) return nominalAxisZ;
        double p = s / armLength;
        return nominalAxisZ - armZ + armX * Math.sin(p) + armZ * Math.cos(p);
    }

    /** Unit direction (robot x, z) in which the roller axis moves when the slide grows: straight back, or along the hinge arc. */
    private double[] pathDir(double s) {
        if (armLength <= 0) return new double[]{-1, 0};
        double p = s / armLength;
        return new double[]{(-armX * Math.sin(p) - armZ * Math.cos(p)) / armLength, (armX * Math.cos(p) - armZ * Math.sin(p)) / armLength};
    }
    public double halfLength() { return halfLength; }

    @Override
    public void update(Robot robot, Ball ball, double dt) {
        double target = targetRpm * 2 * Math.PI / 60.0;
        // plain DC motor at a constant voltage (no speed controller): V = ke * target gives the target speed unloaded; under
        // load the speed drops and the torque rises along the motor's torque-speed line, kt (V - ke w) / R, up to the current limit
        double volts = motor.ke * target;
        // optional proportional speed controller (dribblerSpeedGain > 0): extra voltage to hold the commanded speed under load,
        // limited by the supply voltage (the motor current limit still applies)
        if (specs.dribblerSpeedGain > 0) volts += specs.dribblerSpeedGain * (target - omega);
        double motorTorque = motor.torque(volts, omega);
        double ballTorque = 0;
        contact = false;
        contactNormalForce = 0;
        axialForce = 0;

        double axisX = axisX(slide), axisZ = axisZ(slide);
        double[] path = pathDir(slide);
        double ballFx = 0, ballFz = 0; // roller -> ball force in robot x (forward) and z (up) going through the damper
        Vector2D bl = robot.toLocal(ball.position2D());
        double dx = bl.getX() - axisX, dz = ball.z() - axisZ;
        double dist = Math.hypot(dx, dz);
        double depth = ball.radius() + radius - dist;
        if (Math.abs(bl.getY()) <= halfLength && depth > 0 && dist > 1e-9) {
            double nlx = dx / dist, nlz = dz / dist;
            Vector2D nxy = robot.rotateToWorld(nlx, 0);
            Vector3D n = new Vector3D(nxy.getX(), nxy.getY(), nlz);
            Vector2D axisPoint = robot.toWorld(axisX, bl.getY());
            Vector2D contactXY = axisPoint.add(nxy.scalarMultiply(radius));
            Vector3D axisDir = new Vector3D(-Math.sin(robot.heading()), Math.cos(robot.heading()), 0);
            Vector3D rc = n.scalarMultiply(radius);
            Vector2D rv = robot.velocityAt(contactXY);
            Vector2D slideWorld = robot.rotateToWorld(slideVel * path[0], 0);
            Vector3D surfaceVel = new Vector3D(rv.getX() + slideWorld.getX(), rv.getY() + slideWorld.getY(), slideVel * path[1])
                    .add(axisDir.scalarMultiply(omega).crossProduct(rc));

            // the roller surface is driven by the motor and has inertia: the ball sticks to it (rubber, high mu) and loads the motor
            // while the roller is pushed back after a hard hit its rubber grips the ball less (rollerSinkFrictionScale)
            BallContacts.Material mat = sinking && specs.rollerSinkFrictionScale < 1
                    ? new BallContacts.Material(rubber.stiffness(), rubber.dampingRatio(), rubber.mu() * specs.rollerSinkFrictionScale) : rubber;
            Vector3D f = BallContacts.resolve(ball, n, depth, surfaceVel, mat, dt,
                    axisDir.crossProduct(n).normalize(), radius * radius / (rollerInertia + motor.rotorInertia));
            axialForce = new Vector2D(f.getX(), f.getY()).dotProduct(robot.rotateToWorld(1, 0));
            if (specs.rollerDamperEnabled && specs.rollerSinkSpeed > 0 && !sinking) {
                // the roller only sinks back on a hard hit: the ball approaches the roller faster than rollerSinkSpeed
                Vector3D bv = ball.velocity();
                Vector2D rel = new Vector2D(bv.getX(), bv.getY()).subtract(robot.velocityAt(contactXY));
                double approach = -rel.dotProduct(robot.rotateToWorld(1, 0)); // towards the robot, positive
                // a fast spinning roller makes the hit harder (the rubber is loaded by the spin as well): the roller surface speed
                // counts with rollerSinkSpinFactor
                double effective = approach + specs.rollerSinkSpinFactor * Math.abs(omega) * radius;
                if (approach > 0 && effective > specs.rollerSinkSpeed) sinking = true;
                if (DEBUG_SINK && approach > 0.05) System.out.printf(java.util.Locale.ROOT, "[sink] t=%.3f approach=%.3f surface=%.3f effective=%.3f sink=%b%n",
                        robot.time(), approach, Math.abs(omega) * radius, effective, sinking);
            }
            if (specs.rollerDamperEnabled && (specs.rollerSinkSpeed <= 0 || sinking)) {
                // axial part goes through the slider (and its spring/damper) to the robot, lateral part directly
                Vector2D fxy = new Vector2D(f.getX(), f.getY());
                double fx = fxy.dotProduct(robot.rotateToWorld(1, 0)), fy = fxy.dotProduct(robot.rotateToWorld(0, 1));
                ballFx = fx;
                ballFz = f.getZ();
                if (!ball.isContested(robot.time())) robot.applyForceAt(contactXY, robot.rotateToWorld(0, -fy));
            } else {
                robot.applyBallReaction(ball, contactXY, new Vector2D(-f.getX(), -f.getY()));
            }
            ballTorque = rc.crossProduct(f.negate()).dotProduct(axisDir);
            contact = true;
            lastContactTime = robot.time();
            contactNormalForce = f.dotProduct(n);
            ball.markTouched(robot, robot.time());
        }
        if (specs.rollerDamperEnabled && (specs.rollerSinkSpeed <= 0 || sinking)) {
            stepSlider(robot, axisX, ballFx, ballFz, path, dt);
            // back on the stop and the ball has left the roller for a moment: held rigidly again until the next hard hit
            // (while the ball stays pressed against the roller after the hit, e.g. the robot keeps pushing, it stays released)
            if (specs.rollerSinkSpeed > 0 && slide <= 0 && slideVel <= 0 && robot.time() - lastContactTime > SINK_RELEASE_TIME) sinking = false;
        }
        double j = rollerInertia + motor.rotorInertia;
        omega += (motorTorque + ballTorque) / j * dt;
    }

    /**
     * Spring (with preload, resting on the nominal stop) + damper + end stops between robot and roller, along the roller path
     * (straight back, or the arc about the hinge). ballFx/ballFz: roller -> ball force (robot x forward, z up); the ball pushes
     * the roller with the opposite force, and its component along the path drives the slide.
     */
    private void stepSlider(Robot robot, double axisX, double ballFx, double ballFz, double[] path, double dt) {
        double m = specs.rollerSlideMass;
        double fBallRear = -ballFx * path[0] - ballFz * path[1];
        double spring = -(specs.rollerPreload + specs.rollerSpringK * slide); // robot -> roller, rearward positive
        double damper = -specs.rollerDampingC * slideVel;
        double a = (fBallRear + spring + damper) / m;
        double v0 = slideVel;
        slideVel += a * dt;
        slide += slideVel * dt;
        if (slide < 0) { // nominal stop: the preload holds the roller here
            slide = 0;
            if (slideVel < 0) slideVel = 0;
        } else if (slide > specs.rollerStroke) { // fully retracted
            slide = specs.rollerStroke;
            if (slideVel > 0) slideVel = 0;
        }
        double aActual = (slideVel - v0) / dt;
        // horizontal force of the robot (hinge, spring, damper, stops) on the roller assembly = its momentum change minus the ball
        // force on it; the robot gets the opposite (the part of the ball force across the path goes through the hinge)
        double robotOnRollerX = m * aActual * path[0] + ballFx;
        robot.applyForceAt(robot.toWorld(axisX, 0), robot.rotateToWorld(-robotOnRollerX, 0));
    }
}
