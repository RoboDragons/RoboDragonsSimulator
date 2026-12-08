package ssl.sim.robot;

import ssl.sim.ball.BallContacts;

/**
 * Static robot parameters. Defaults follow the RoboCup SSL rules: the robot must fit in a cylinder
 * of 180 mm diameter and 150 mm height; kick speed is limited to 6.5 m/s.
 * All angles are stored counter-clockwise seen from above, measured from the robot's front (+x).
 */
public class RobotSpecs {
    public double radius = 0.09;
    public double height = 0.15;
    public double mass = 2.5;
    /** Yaw inertia [kg m^2]; 0 = derive from mass and radius (0.45 m r^2). */
    public double inertia = 0;
    /** Distance from robot centre to the flat front face of the convex hull. */
    public double centerToDribbler = 0.075;
    public double maxLinearKickSpeed = 6.5;
    public double maxChipKickSpeed = 6.5;

    // movement limits
    public double accSpeedupAbsoluteMax = 5.0;
    public double accSpeedupAngularMax = 50.0;
    public double accBrakeAbsoluteMax = 5.0;
    public double accBrakeAngularMax = 50.0;
    public double velAbsoluteMax = 4.0;
    public double velAngularMax = 10.0;

    /** Wheel positions as CCW angles [rad]: front right, back right, back left, front left. */
    public double[] wheelAngles = {Math.toRadians(-60), Math.toRadians(-135), Math.toRadians(135), Math.toRadians(60)};
    public double wheelMountRadius = 0.082;
    public double wheelRadius = 0.0295;
    public double gearRatio = 3.33;

    // ---- drive model --------------------------------------------------------------------------------
    /**
     * "ER_FORCE": body-level velocity control like the ER-Force simulator-cli (SimRobot): the body acceleration is
     * (v_cmd - v) / erVelocityTimeConstant, limited through the wheel coupling of the 2014 robot generation, applied as a
     * force/torque on the body; the command expires after commandTimeout and the robot then coasts with damping.
     * "MOTOR": wheel-level model (DC motor, gearbox, PI wheel speed loop, traction) with command acceleration limits.
     */
    public String driveModel = "ER_FORCE";
    /** ER-Force corrects half of the velocity error per 5 ms sub-step: tau = 5 ms / ln 2. */
    public double erVelocityTimeConstant = 0.005 / Math.log(2);
    /** Wheel acceleration limits [rev/s^2] of the ER-Force robot generations (simulation_limits). */
    public double erWheelAccelSpeedup = 35, erWheelAccelBrake = 30;
    /**
     * ER_FORCE: wheel acceleration limit [rev/s^2] for standing one's ground: while the robot is commanded to stand still (and is
     * not fast) its wheels hold it against an external push with this much force. 120 rev/s^2 of a 45 mm wheel is 17 m/s^2,
     * about the grip of the wheels (wheelMuTraction * g), and much more than the force the robot can push with
     * (erWheelAccelSpeedup): as for real robots, pushing a robot that stays put does not move it.
     */
    public double erWheelAccelHold = 120;
    /** Friction coefficient between the wheels and the floor: wheel traction (mu * normal load) bounds every drive force. */
    public double wheelMuTraction = 2.0;
    /**
     * MOTOR: fraction of the wheel traction that can be used to push in the commanded direction (power / acceleration limited);
     * resisting a push (braking, holding, standing still) can use all of it.
     */
    public double wheelPushRatio = 0.65;
    /** Diameter used by ER-Force to convert wheel revolutions to body speed. */
    public double erWheelDiameter = 0.045;
    /** Commands expire after this time without a new one (robot coasts). */
    public double commandTimeout = 0.1;
    /** Damping of a coasting robot [1/s], bullet damping 0.7 / 0.8 of the ER-Force simulator. */
    public double erLinearDamping = -Math.log(1 - 0.7), erAngularDamping = -Math.log(1 - 0.8);
    /** ER-Force "robot_rotation_error": yaw acceleration added per forward acceleration. */
    public double rotationError = 0;

    // ---- ball handling geometry (robot frame: x forward, z up) -------------------------------------
    // With the roller pushed back to its rigid stop the ball centre is at compressedHoldX(): its rear is ballCoverage * diameter
    // inside the convex hull (SSL rule: at most 20 % of the ball may be covered when seen from above). With the roller extended
    // the ball is first touched at holdX(), further out; the extended roller sticks out of the flat front face and is then the
    // front of the hull, which shrinks again as the roller retracts. Roller and chipper plate touch the ball at the given contact angles:
    //   roller  : behind/above the ball centre, normal pointing forward-down at rollerContactAngleDeg above horizontal
    //   chipper : behind/below the ball centre, normal pointing forward-up at chipperContactAngleDeg below horizontal
    // The roller is therefore always above the kick devices (chipper plate and straight kicker plate).
    public static final double BALL_RADIUS = 0.0215;
    public double ballCoverage = 0.20;
    public double rollerRadius = 0.010;
    public double rollerHalfLength = 0.030;
    /**
     * While the roller is the front of the hull the coverage is (R + r)(1 - cos angle) / 2R wherever the roller is, so this angle
     * must not exceed about 43.4 deg; at 43 deg the retracted roller is just level with the front face and the chipper tip.
     */
    public double rollerContactAngleDeg = 43;
    public boolean chipperEnabled = true;
    /**
     * The chipper plate reaches down to just above the ground (tip about 1 mm high) without leaving the hull: with the tip that low,
     * a contact angle above about 30 deg would put the tip in front of the hull face.
     */
    public double chipperContactAngleDeg = 30;
    public double chipperPlateLength = 0.006;
    public double chipperTipExtension = 0.0113;
    public double notchHalfWidth = 0.0325;
    /**
     * Half distance between the side catches: the parts of the hull on both sides of the dribbler notch whose inner faces can
     * touch the ball laterally. Independent of the notch width used for the kicker / chipper plates; a value >= radius removes them.
     */
    public double sideCatchHalfWidth = 0.0325;
    // front-back damper of the roller (spring + damper + stroke); the roller can retract rearwards by a few millimetres up to a
    // rigid stop. At that stop the ball is covered by ballCoverage; with the roller extended it is covered less.
    public boolean rollerDamperEnabled = true;
    public double rollerStroke = 0.003;
    /** Soft enough that the pull of the running roller (about 0.9 N) draws the held ball in up to the rigid stop. */
    public double rollerSpringK = 100;
    public double rollerPreload = 0.4;
    public double rollerDampingC = 5.3;
    public double rollerSlideMass = 0.03;
    /**
     * Hinged roller damper: distance of the hinge below the roller axis [m]; the roller assembly swings rearwards about the hinge
     * (the roller moves back and slightly down along an arc). 0 = the roller slides straight back.
     */
    public double rollerPivotDepth = 0.0;
    /** Hinged roller damper: hinge position along the robot's x axis relative to the roller axis, forward positive [m]. */
    public double rollerPivotX = 0.0;
    /** With the roller damper: a hit faster than this [m/s] counts as a hard hit, see rollerSinkFrictionScale (0 = never). */
    public double rollerSinkSpeed = 0.0;
    /** Share of the roller surface speed added to the hit speed when deciding whether a hit is hard [-] (0 = hit speed only). */
    public double rollerSinkSpinFactor = 0.0;
    /** Factor on the roller rubber friction after a hard hit, until the ball has left the roller [-] (1 = unchanged). */
    public double rollerSinkFrictionScale = 1.0;
    /** Dribbler motor torque constant [Nm/A] (= back-EMF constant [V s/rad]). */
    public double dribblerMotorKt = 0.0095;
    /** Dribbler motor winding resistance [ohm]. */
    public double dribblerMotorResistance = 0.5;
    /** Dribbler motor current limit [A]. */
    public double dribblerMotorMaxCurrent = 15.0;
    /** Proportional gain of the dribbler speed controller [V s/rad]; 0 = constant voltage (no controller). */
    public double dribblerSpeedGain = 0.0;
    /** Moment of inertia of the dribbler roller (without the motor rotor) [kg m^2]. */
    public double rollerInertia = 5.0e-6;
    /** Plate stroke [m] of the kicker. */
    public double kickerStroke = 0.02;
    /**
     * Largest gap [m] between the kicker plate and the ball (along the kick direction) for which a kick still reaches the ball:
     * the stroke is extended to cover the gap, so a ball that is close but not touching is kicked at the commanded speed.
     */
    public double kickReach = 0.01;

    /** Bare metal (aluminium / steel) against the ball: dry friction of about 0.4; used by the chipper plate and the side catches. */
    private static final BallContacts.Material METAL_ON_BALL = new BallContacts.Material(5.0e4, 0.5, 0.4);

    // ---- ball contact materials (stiffness [N/m], dampingRatio, friction coefficient mu) -------------
    /** Rubber roller against the ball (mu 2.0, high-grip silicone / polyurethane). */
    public BallContacts.Material dribblerMaterial = new BallContacts.Material(3.0e4, 0.8, 2.0);
    /** Chipper plate (passive support of the held ball): bare metal like the catches, but the ball lies on a flat surface (a contact patch, not an edge), so a bit more friction. */
    public BallContacts.Material chipperMaterial = new BallContacts.Material(5.0e4, 0.5, 0.5);
    /** Metal kicker plate: stiff, strongly damped (little rebound). */
    public BallContacts.Material kickerMaterial = new BallContacts.Material(1.0e5, 0.7, 0.4);
    /** Robot body (hull) against the ball. */
    public BallContacts.Material bodyMaterial = new BallContacts.Material(5.0e4, 0.3, 0.5);
    /** Side catches (hull parts beside the dribbler notch) against the ball. */
    public BallContacts.Material sideCatchMaterial = METAL_ON_BALL;
    public double kickerPlateThickness = 0.006;
    public double kickerPlateHeight = 0.008;

    /** Ball centre x when touching the extended roller (equals compressedHoldX() without a damper). */
    public double holdX() { return centerToDribbler + BALL_RADIUS * (1 - 2 * nominalCoverage()); }

    /**
     * Coverage with the roller at its nominal (extended) position. With a damper the nominal position is chosen so
     * that even a fully retracted roller (ball pushed back by the stroke) covers at most {@code ballCoverage}.
     */
    public double nominalCoverage() {
        // also for a roller that only sinks on a hard hit (rollerSinkSpeed > 0): the rigid stop must never let the ball in
        // deeper than ballCoverage
        return ballCoverage - heldBallTravel() / (2 * BALL_RADIUS);
    }

    /**
     * How far the held ball moves rearwards while the roller retracts from its extended position to the rigid stop. For a straight
     * slide this is the stroke; a hinged roller also drops a little on its arc, so the ball (which stays on the ground) moves less.
     */
    public double heldBallTravel() {
        if (!rollerDamperEnabled) return 0;
        if (rollerPivotDepth <= 0) return rollerStroke;
        double ax = -rollerPivotX, az = rollerPivotDepth, p = rollerStroke / Math.hypot(ax, az);
        double back = rollerRetraction();
        double drop = az - ax * Math.sin(p) - az * Math.cos(p);      // downward movement of the roller axis
        double d = BALL_RADIUS + rollerRadius, a = Math.toRadians(rollerContactAngleDeg);
        double dz = d * Math.sin(a) - drop;                          // roller axis above the ball centre when retracted
        return d * Math.cos(a) + back - Math.sqrt(d * d - dz * dz);
    }

    /** Rearward movement of the roller axis between the extended position and the rigid stop. */
    private double rollerRetraction() {
        if (!rollerDamperEnabled) return 0;
        if (rollerPivotDepth <= 0) return rollerStroke;
        double ax = -rollerPivotX, az = rollerPivotDepth, p = rollerStroke / Math.hypot(ax, az);
        return ax - ax * Math.cos(p) + az * Math.sin(p);
    }

    /** Front of the roller at its extended position. */
    public double rollerFrontX() { return rollerAxisX() + rollerRadius; }

    /** Front of the roller at the rigid stop. */
    public double retractedRollerFrontX() { return rollerFrontX() - rollerRetraction(); }

    /** Coverage at the rigid stop or with the roller extended, whichever is larger. */
    public double maxTopViewCoverage() {
        double hull = Math.max(centerToDribbler, retractedRollerFrontX());
        return Math.max(topViewCoverage(), (hull - (compressedHoldX() - BALL_RADIUS)) / (2 * BALL_RADIUS));
    }

    public double rollerAxisX() { return holdX() - (BALL_RADIUS + rollerRadius) * Math.cos(Math.toRadians(rollerContactAngleDeg)); }

    public double rollerAxisZ() { return BALL_RADIUS + (BALL_RADIUS + rollerRadius) * Math.sin(Math.toRadians(rollerContactAngleDeg)); }

    /** Ball centre x when the roller is fully retracted: ballCoverage of the diameter is inside the hull (seen from above). */
    public double compressedHoldX() { return centerToDribbler + BALL_RADIUS * (1 - 2 * ballCoverage); }

    /** Point where the chipper plate surface touches the ball at the compressed hold position (x, z). */
    public double[] chipperContact() {
        double d = Math.toRadians(chipperContactAngleDeg);
        return new double[]{compressedHoldX() - BALL_RADIUS * Math.cos(d), BALL_RADIUS * (1 - Math.sin(d))};
    }

    /** Front (low) end of the chipper plate (x, z): slightly beyond the contact point, along the plate surface. */
    public double[] chipperTip() {
        double d = Math.toRadians(chipperContactAngleDeg);
        double[] c = chipperContact();
        return new double[]{c[0] + chipperTipExtension * Math.sin(d), Math.max(0.001, c[1] - chipperTipExtension * Math.cos(d))};
    }

    /** Rear (high) end of the chipper plate (x, z). */
    public double[] chipperTop() {
        double d = Math.toRadians(chipperContactAngleDeg);
        double[] c = chipperContact();
        return new double[]{c[0] - chipperPlateLength * Math.sin(d), c[1] + chipperPlateLength * Math.cos(d)};
    }

    /** Front face of the (retracted) straight kicker plate: just behind the ball's rear tip at centre height. */
    public double kickerFrontX() { return compressedHoldX() - BALL_RADIUS - 0.001; }

    public double kickerCenterZ() { return BALL_RADIUS; }

    /** x of the floor of the dribbler notch, behind the roller. */
    public double notchFloorX() { return rollerAxisX() - rollerRadius - 0.005; }

    /**
     * Fraction of the ball diameter inside the convex hull (seen from above) when the ball touches the extended roller. The hull
     * front is the flat face or the roller, whichever is further out.
     */
    public double topViewCoverage() {
        return (Math.max(centerToDribbler, rollerFrontX()) - (holdX() - BALL_RADIUS)) / (2 * BALL_RADIUS);
    }

    /** Frontmost x of any device with the roller at the rigid stop; must not exceed the flat front face. */
    public double frontmostDeviceX() {
        return Math.max(retractedRollerFrontX(), Math.max(chipperEnabled ? chipperTip()[0] : -1, kickerFrontX()));
    }

    /** Human-readable layout problems (empty if the layout is consistent). */
    public java.util.List<String> validateLayout() {
        java.util.List<String> p = new java.util.ArrayList<>();
        if (maxTopViewCoverage() > 0.2 + 1e-9) p.add("ball covered more than 20 % from above");
        if (frontmostDeviceX() > centerToDribbler + 1e-9) p.add("a device sticks out of the front face with the roller retracted");
        if (Math.hypot(rollerFrontX(), rollerHalfLength) > radius + 1e-9) p.add("the extended roller leaves the robot diameter");
        if (chipperEnabled && rollerAxisZ() - rollerRadius <= chipperTop()[1])
            p.add("roller is not above the chipper plate");
        if (rollerAxisZ() - rollerRadius <= kickerCenterZ() + kickerPlateHeight / 2)
            p.add("roller is not above the kicker plate");
        return p;
    }

    public double effectiveInertia() { return inertia > 0 ? inertia : 0.45 * mass * radius * radius; }

    public RobotSpecs copy() {
        RobotSpecs s = new RobotSpecs();
        s.radius = radius;
        s.height = height;
        s.mass = mass;
        s.inertia = inertia;
        s.centerToDribbler = centerToDribbler;
        s.maxLinearKickSpeed = maxLinearKickSpeed;
        s.maxChipKickSpeed = maxChipKickSpeed;
        s.accSpeedupAbsoluteMax = accSpeedupAbsoluteMax;
        s.accSpeedupAngularMax = accSpeedupAngularMax;
        s.accBrakeAbsoluteMax = accBrakeAbsoluteMax;
        s.accBrakeAngularMax = accBrakeAngularMax;
        s.driveModel = driveModel;
        s.erVelocityTimeConstant = erVelocityTimeConstant;
        s.erWheelAccelSpeedup = erWheelAccelSpeedup;
        s.erWheelAccelBrake = erWheelAccelBrake;
        s.erWheelAccelHold = erWheelAccelHold;
        s.wheelMuTraction = wheelMuTraction;
        s.wheelPushRatio = wheelPushRatio;
        s.erWheelDiameter = erWheelDiameter;
        s.commandTimeout = commandTimeout;
        s.erLinearDamping = erLinearDamping;
        s.erAngularDamping = erAngularDamping;
        s.rotationError = rotationError;
        s.velAbsoluteMax = velAbsoluteMax;
        s.velAngularMax = velAngularMax;
        s.wheelAngles = wheelAngles.clone();
        s.wheelMountRadius = wheelMountRadius;
        s.wheelRadius = wheelRadius;
        s.gearRatio = gearRatio;
        s.rollerRadius = rollerRadius;
        s.ballCoverage = ballCoverage;
        s.rollerHalfLength = rollerHalfLength;
        s.rollerContactAngleDeg = rollerContactAngleDeg;
        s.chipperEnabled = chipperEnabled;
        s.chipperContactAngleDeg = chipperContactAngleDeg;
        s.chipperPlateLength = chipperPlateLength;
        s.chipperTipExtension = chipperTipExtension;
        s.notchHalfWidth = notchHalfWidth;
        s.sideCatchHalfWidth = sideCatchHalfWidth;
        s.rollerDamperEnabled = rollerDamperEnabled;
        s.rollerStroke = rollerStroke;
        s.rollerSpringK = rollerSpringK;
        s.rollerPreload = rollerPreload;
        s.rollerDampingC = rollerDampingC;
        s.rollerSlideMass = rollerSlideMass;
        s.rollerPivotDepth = rollerPivotDepth;
        s.rollerPivotX = rollerPivotX;
        s.rollerSinkSpeed = rollerSinkSpeed;
        s.rollerSinkSpinFactor = rollerSinkSpinFactor;
        s.rollerSinkFrictionScale = rollerSinkFrictionScale;
        s.dribblerMotorKt = dribblerMotorKt;
        s.dribblerMotorResistance = dribblerMotorResistance;
        s.dribblerMotorMaxCurrent = dribblerMotorMaxCurrent;
        s.dribblerSpeedGain = dribblerSpeedGain;
        s.rollerInertia = rollerInertia;
        s.kickerStroke = kickerStroke;
        s.kickReach = kickReach;
        s.dribblerMaterial = dribblerMaterial;
        s.chipperMaterial = chipperMaterial;
        s.kickerMaterial = kickerMaterial;
        s.bodyMaterial = bodyMaterial;
        s.sideCatchMaterial = sideCatchMaterial;
        s.kickerPlateThickness = kickerPlateThickness;
        s.kickerPlateHeight = kickerPlateHeight;
        return s;
    }
}
