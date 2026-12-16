package zsim;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.*;

import java.util.*;

/** The fake robot and field. Physics runs in 1 ms steps every time the auto finishes a loop. */
public class SimWorld {
    private static SimWorld instance;
    public static SimWorld get() { return instance; }

    final SimConfig cfg;
    final Random rng;
    final HardwareMap hw = new HardwareMap();
    final SimTelemetry tel = new SimTelemetry();

    // match state
    enum State { INIT, RUNNING, STOPPED }
    State state = State.INIT;
    double initStart, matchStart = Double.NaN;
    int callsSinceTick = 0;

    // robot pose (field inches, heading CCW deg)
    double x, y, h, vF, vS, w;
    double imuZero = 0;

    // devices
    final SimMotor fl, fr, bl, br, intake, transfer, shooter, turret;
    final SimServo flap, ramp;
    double flyTps = 0;            // physical flywheel speed (positive = shooting direction)
    double turretTicks = 0, turretVel = 0, turretEncoderZero = 0;
    final double[] wheelIn = new double[4], wheelV = new double[4], wheelZero = new double[4]; // FL FR BL BR
    double startXf, startYf;

    // game pieces
    int stored, pollenLeft;
    double feedClock = 0; boolean feedFirst = true;
    double pickupClock = 0;

    // camera
    double nextFrameAt = 0, lastFrameTime = -1;
    List<LLResultTypes.FiducialResult> lastFrame = new ArrayList<>();
    final List<double[]> tags = new ArrayList<>(); // {id, x, y, z, cellBaseId}
    final Set<Integer> upBases = new HashSet<>();

    // results
    final List<Map<String, Object>> launches = new ArrayList<>();
    final List<String> warnings = new ArrayList<>();
    final List<double[]> samples = new ArrayList<>();
    final List<Object[]> phases = new ArrayList<>();
    double nextSampleAt = 0;
    boolean hitHiveLogged = false, hitWallLogged = false, turretStopLogged = false, busyLoopLogged = false;
    double firstTagSeenAt = Double.NaN;
    double doneAt = Double.NaN;
    int picked = 0;

    public SimWorld(SimConfig cfg) {
        this.cfg = cfg;
        this.rng = new Random(cfg.seed);
        instance = this;
        SimClock.reset();
        initStart = SimClock.seconds();

        double mirror = cfg.red ? 1 : -1;
        double startH = cfg.startHeadingDeg;
        if (cfg.aimStartAtCell) startH = headingToCellFrom(cfg.startX, cfg.startY);
        startH += cfg.headingNoiseDeg;
        x = (cfg.startX + cfg.startDx) * mirror;
        y = cfg.startY + cfg.startDy;
        h = cfg.red ? startH : 180 - startH;
        startXf = x; startYf = y;

        // mount = which way the motor is physically installed. Left drive motors are flipped, like a real robot.
        fl = new SimMotor(-1); bl = new SimMotor(-1); fr = new SimMotor(1); br = new SimMotor(1);
        intake = new SimMotor(1); transfer = new SimMotor(-1); shooter = new SimMotor(-1); turret = new SimMotor(1);
        flap = new SimServo(0.3); ramp = new SimServo(0.8);
        hw.put("FL", fl); hw.put("FR", fr); hw.put("BL", bl); hw.put("BR", br);
        hw.put("Intake", intake); hw.put("Transfer", transfer); hw.put("Shooter", shooter);
        hw.put("Flap", flap); hw.put("Ramp", ramp);
        if (cfg.turretPresent) hw.put("Turret", turret);
        if (cfg.limelightPresent) hw.put("limelight", new SimLimelight());
        hw.put("imu", new SimImu());
        if (cfg.pinpointPresent) hw.put("pinpoint", new SimPinpoint());

        stored = cfg.preload;
        pollenLeft = cfg.pollenAtPickup;

        // HIVE tags: 4-tag cluster on the bottom of each CELL, facing down
        double[][] cells = {
                {30, -cfg.hiveX, +cfg.cellY}, {34, -cfg.hiveX, -cfg.cellY},
                {38, +cfg.hiveX, -cfg.cellY}, {42, +cfg.hiveX, +cfg.cellY}};
        double s = cfg.tagSpacingIn / 2;
        double[][] offs = {{-s, -s}, {-s, s}, {s, -s}, {s, s}};
        for (double[] c : cells)
            for (int i = 0; i < 4; i++)
                tags.add(new double[]{c[0] + i, c[1] + offs[i][0], c[2] + offs[i][1], cfg.tagHeightIn, c[0]});
        for (String b : cfg.upCells.split(",")) if (!b.trim().isEmpty()) upBases.add(Integer.parseInt(b.trim()));
    }

    /** RED start heading so that the planned forward + strafe ends facing our up CELL (nominal strafe slip). */
    double headingToCellFrom(double sx, double sy) {
        double cx = -cfg.hiveX, cy = -cfg.cellY;   // RED up CELL (34) in the default layout
        double hd = 0;
        for (int i = 0; i < 60; i++) {
            double hr = Math.toRadians(hd), side = cfg.planStrafeIn * 0.80;
            double px = sx + cfg.planFwdIn * Math.cos(hr) + side * Math.sin(hr);
            double py = sy + cfg.planFwdIn * Math.sin(hr) - side * Math.cos(hr);
            hd = Math.toDegrees(Math.atan2(cy - py, cx - px));
        }
        return hd;
    }

    // ------------------------------------------------------------------ match flow
    double now() { return SimClock.seconds(); }
    double matchTime() { return Double.isNaN(matchStart) ? 0 : now() - matchStart; }

    private void watchdog() {
        if (++callsSinceTick > 20000) {
            if (!busyLoopLogged) { warn("A loop ran 20000 times without telemetry.update(). Sim forced time forward."); busyLoopLogged = true; }
            loopTick();
        }
    }

    public boolean opModeInInit() {
        watchdog();
        if (state == State.INIT && now() - initStart >= cfg.initSec) {
            state = State.RUNNING;
            matchStart = now();
        }
        return state == State.INIT;
    }

    public boolean opModeIsActive() {
        watchdog();
        if (state == State.INIT) return false;
        if (state == State.RUNNING && matchTime() >= cfg.autoSec) state = State.STOPPED;
        return state == State.RUNNING;
    }

    public boolean isStopRequested() { return state == State.STOPPED; }
    public boolean isStarted() { return state != State.INIT; }

    /** One robot loop: move time forward by about one loop period and run physics. */
    public java.util.function.BiConsumer<Double, Object> driver;   // scripted gamepads for TeleOp tests
    public Object opMode;
    boolean pushed = false;

    public void loopTick() {
        callsSinceTick = 0;
        if (driver != null && state == State.RUNNING) driver.accept(matchTime(), opMode);
        if (!pushed && cfg.pushAtSec >= 0 && state == State.RUNNING && matchTime() >= cfg.pushAtSec) {
            vS += cfg.pushIps; w += cfg.pushDps; pushed = true;
        }
        double dt = cfg.loopSec + (rng.nextDouble() * 2 - 1) * cfg.loopJitter;
        int n = Math.max(1, (int) Math.round(dt / 0.001));
        for (int i = 0; i < n; i++) step(dt / n);
        String p = tel.phase;
        if (phases.isEmpty() || !phases.get(phases.size() - 1)[1].equals(p)) phases.add(new Object[]{round(matchTime()), p});
        if ("done".equals(p) && Double.isNaN(doneAt)) doneAt = matchTime();
    }

    /** After the OpMode returns, the SDK cuts power. Let the robot coast until the end of AUTO. */
    void finishMatch() {
        if (state == State.INIT) { state = State.RUNNING; matchStart = now(); }
        for (SimMotor m : new SimMotor[]{fl, fr, bl, br, intake, transfer, shooter, turret}) m.power = 0;
        while (matchTime() < cfg.autoSec) step(0.001);
        state = State.STOPPED;
    }

    // ------------------------------------------------------------------ physics
    private double dead(double p) {
        double db = cfg.wheelDeadband;
        return Math.abs(p) <= db ? 0 : Math.signum(p) * (Math.abs(p) - db) / (1 - db);
    }

    /** Physical wheel power. RUN_TO_POSITION works like the REV hub: P on the tick error, capped at |power|. */
    double wheelCmd(SimMotor m, int i) {
        if (m.mode == DcMotor.RunMode.RUN_TO_POSITION) {
            double cur = (wheelIn[i] - wheelZero[i]) * cfg.driveTicksPerIn;
            double err = m.target - cur;
            if (Math.abs(err) <= 5) return 0;
            return Math.max(-1, Math.min(1, err / 60.0)) * Math.abs(m.power);
        }
        if (m.mode == DcMotor.RunMode.STOP_AND_RESET_ENCODER) return 0;
        return m.physical();
    }

    void step(double dt) {
        SimClock.advance(dt);
        boolean running = state == State.RUNNING;

        // --- drivetrain
        double pfl = wheelCmd(fl, 0), pfr = wheelCmd(fr, 1), pbl = wheelCmd(bl, 2), pbr = wheelCmd(br, 3);
        double wfl = dead(pfl), wfr = dead(pfr), wbl = dead(pbl), wbr = dead(pbr);
        double rawS = (pfl - pfr - pbl + pbr) / 4;
        double rawF = (pfl + pfr + pbl + pbr) / 4;
        if (cfg.strafeStall > 0 && Math.abs(rawS) <= cfg.strafeStall && Math.abs(rawF) < 0.05 && Math.abs(rawS) > 0.01) {
            wfl = wfr = wbl = wbr = 0;   // heavy robot: too little strafe power, wheels don't turn
        }
        double f = (wfl + wfr + wbl + wbr) / 4, s = (wfl - wfr - wbl + wbr) / 4, t = (wfl - wfr + wbl - wbr) / 4;
        double vFd = f * cfg.driveMaxIps * cfg.driveScale;
        double vSd = s * cfg.driveMaxIps * cfg.strafeEff * cfg.driveScale * (1 + Math.signum(s) * cfg.strafeAsym / 2);
        double wd = -t * cfg.turnMaxDps * cfg.driveScale + cfg.strafeDriftDps * s;
        double a = Math.min(1, dt / cfg.driveTau);
        vF += (vFd - vF) * a; vS += (vSd - vS) * a; w += (wd - w) * a;
        double[] wp = {wfl, wfr, wbl, wbr};
        for (int i = 0; i < 4; i++) {          // wheel surface travel, for the drive encoders
            wheelV[i] += (wp[i] * cfg.driveMaxIps * cfg.driveScale - wheelV[i]) * a;  // wheels don't feel strafe slip
            wheelIn[i] += wheelV[i] * dt;
        }
        double hr = Math.toRadians(h);
        x += (vF * Math.cos(hr) + vS * Math.sin(hr)) * dt;
        y += (vF * Math.sin(hr) - vS * Math.cos(hr)) * dt;
        h = AngleUnit.normalizeDegrees(h + w * dt);
        double lim = 72 - cfg.robotHalf;
        if (Math.abs(x) > lim || Math.abs(y) > lim) {
            x = Math.max(-lim, Math.min(lim, x)); y = Math.max(-lim, Math.min(lim, y));
            if (running && !hitWallLogged && matchTime() > 0.5) { warn(String.format("Ran into the field wall at %.1f s", matchTime())); hitWallLogged = true; }
        }
        if (running && !hitHiveLogged && Math.abs(x) < cfg.hiveHalfX + cfg.robotHalf && Math.abs(y) < cfg.hiveHalfY + cfg.robotHalf) {
            warn(String.format("Robot touched the HIVE base at %.1f s (x=%.0f, y=%.0f)", matchTime(), x, y));
            hitHiveLogged = true;
        }

        // --- flywheel
        double u = Math.max(-1, Math.min(1, shooter.physical()));
        flyTps += (u * cfg.flyFreeTps - flyTps) * dt / cfg.flyTau;

        // --- flap servo
        flap.move(dt, cfg.flapSpeed);
        ramp.move(dt, cfg.flapSpeed);

        // --- turret (RUN_TO_POSITION model)
        if (cfg.turretPresent) {
            double target = turret.target + turretEncoderZero;
            double cmd = 0;
            if (turret.mode == DcMotor.RunMode.RUN_TO_POSITION) {
                cmd = Math.max(-1, Math.min(1, (target - turretTicks) / cfg.turretFullPowerErrTicks)) * Math.abs(turret.power);
            } else if (turret.mode != DcMotor.RunMode.STOP_AND_RESET_ENCODER) {
                cmd = turret.physical();
            }
            turretVel += (cmd * cfg.turretFreeTps - turretVel) * Math.min(1, dt / 0.05);
            turretTicks += turretVel * dt;
            double stop = cfg.turretHardStopDeg * cfg.turretTicksPerDeg;
            if (Math.abs(turretTicks) > stop) {
                turretTicks = Math.signum(turretTicks) * stop; turretVel = 0;
                if (!turretStopLogged) { warn("Turret hit its hard stop"); turretStopLogged = true; }
            }
        }

        // --- intake / transfer / launching
        boolean transferOn = transfer.logical() > 0.5;
        boolean intakeOn = intake.logical() > 0.5;
        boolean flapOpen = cfg.flapOpenLow ? flap.pos <= 0.04 : flap.pos >= cfg.flapPassMin;
        if (transferOn && stored > 0 && flapOpen) {
            feedClock += dt;
            if (feedClock >= (feedFirst ? cfg.feedFirstSec : cfg.feedIntervalSec)) {
                launch();
                feedClock = rng.nextDouble() < cfg.feedJamProb ? -cfg.feedJamSec : 0;
                feedFirst = false;
            }
        } else if (!transferOn || !flapOpen) {
            feedClock = 0; feedFirst = true;
        }
        if (intakeOn && vF > cfg.pickupMinFwdIps && pollenLeft > 0 && stored < 4 && running) {
            pickupClock += dt;
            if (pickupClock >= cfg.pickupEverySec) { stored++; pollenLeft--; picked++; pickupClock = 0; }
        }

        // --- camera frames
        if (now() >= nextFrameAt) {
            lastFrame = detect();
            lastFrameTime = now();
            nextFrameAt = now() + 1.0 / cfg.fps;
            if (!lastFrame.isEmpty() && running && Double.isNaN(firstTagSeenAt)) firstTagSeenAt = matchTime();
        }

        // --- samples for the plot
        if (now() >= nextSampleAt) {
            nextSampleAt = now() + 0.05;
            samples.add(new double[]{round(matchTime()), round(x), round(y), round(h), round(flyTps), round(targetTps()),
                    round(turretRightDeg()), round(flap.pos), stored, running ? 1 : 0});
        }
    }

    double targetTps() { return cfg.idealRpm / 60.0 * 28.0; }

    double turretRightDeg() {
        double deg = turretTicks / cfg.turretTicksPerDeg;
        return (cfg.turretPositiveIsRight ? deg : -deg) + cfg.turretZeroErrDeg;
    }

    /** Nearest upward-facing CELL of our alliance: {cx, cy}. */
    double[] ourCell() {
        double[] best = null; double bestD = 1e9;
        for (double[] tg : tags) {
            int base = (int) tg[4];
            boolean ours = cfg.red ? base < 38 : base >= 38;
            if (!ours || !upBases.contains(base)) continue;
            double cx = base == 30 || base == 34 ? -cfg.hiveX : cfg.hiveX;
            double cy = base == 30 || base == 42 ? cfg.cellY : -cfg.cellY;
            double d = Math.hypot(cx - x, cy - y);
            if (d < bestD) { bestD = d; best = new double[]{cx, cy}; }
        }
        return best;
    }

    void launch() {
        stored--;
        double target = targetTps();
        double speedErr = (flyTps - target) / target;
        double aimHeading = h - turretRightDeg();
        double[] cell = ourCell();
        double aimErr = Double.NaN, dist = Double.NaN;
        if (cell != null) {
            double bearing = Math.toDegrees(Math.atan2(cell[1] - y, cell[0] - x));
            aimErr = AngleUnit.normalizeDegrees(bearing - aimHeading);
            dist = Math.hypot(cell[0] - x, cell[1] - y);
        }
        double speed = Math.hypot(vF, vS);
        String phase = tel.phase;
        // CELL opening is ~20 in wide. Call it a good shot if it lands within 5 in of the middle sideways,
        // the flywheel is within 7% of target, and the robot is sitting still.
        double sideMiss = Double.isNaN(aimErr) ? Double.NaN : dist * Math.tan(Math.toRadians(aimErr));
        boolean good = !Double.isNaN(sideMiss) && Math.abs(sideMiss) <= cfg.shotTolIn && Math.abs(speedErr) <= cfg.speedTolPct / 100.0 && speed < 3 && Math.abs(w) < 10;
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("t", round(matchTime()));
        m.put("phase", phase);
        m.put("aimErrDeg", round(aimErr));
        m.put("speedErrPct", round(speedErr * 100));
        m.put("robotSpeedIps", round(speed));
        m.put("distIn", round(dist));
        m.put("sideMissIn", round(sideMiss));
        m.put("good", good);
        launches.add(m);
        if (phase == null || !phase.startsWith("shoot")) warn(String.format("A ball was launched during '%s' at %.1f s (not while shooting)", phase, matchTime()));
        flyTps *= (1 - cfg.ballDropFrac);
        if (!sagged) { cfg.driveScale *= (1 - cfg.batterySag); sagged = true; }
    }
    boolean sagged = false;

    List<LLResultTypes.FiducialResult> detect() {
        List<LLResultTypes.FiducialResult> out = new ArrayList<>();
        if (Math.abs(w) > cfg.blurDps) return out;
        if (rng.nextDouble() < cfg.frameDropProb) return out;
        double hr = Math.toRadians(h), p = Math.toRadians(cfg.camPitchDeg);
        double cx = x + cfg.camFwdIn * Math.cos(hr) + cfg.camRightIn * Math.sin(hr);
        double cy = y + cfg.camFwdIn * Math.sin(hr) - cfg.camRightIn * Math.cos(hr);
        double cz = cfg.camHeightIn;
        double fpx = (cfg.imageWidthPx / 2) / Math.tan(Math.toRadians(cfg.hFovDeg / 2));
        for (double[] tg : tags) {
            if (!upBases.contains((int) tg[4])) continue;     // CELL facing down: its tags face the ceiling
            double vx = tg[1] - cx, vy = tg[2] - cy, vz = tg[3] - cz;
            double fwd = vx * Math.cos(hr) + vy * Math.sin(hr);
            double left = -vx * Math.sin(hr) + vy * Math.cos(hr);
            double Z = fwd * Math.cos(p) + vz * Math.sin(p);
            double Ydown = fwd * Math.sin(p) - vz * Math.cos(p);
            double X = -left;
            // camera mounted a little crooked (yaw): rotate what it sees
            double e = Math.toRadians(cfg.camYawErrDeg);
            double Xr = X * Math.cos(e) + Z * Math.sin(e), Zr = -X * Math.sin(e) + Z * Math.cos(e);
            X = Xr; Z = Zr;
            if (Z <= 0.1) continue;
            double tx = Math.toDegrees(Math.atan2(X, Z));
            double ty = Math.toDegrees(Math.atan2(-Ydown, Z));
            if (Math.abs(tx) > cfg.hFovDeg / 2 || Math.abs(ty) > cfg.vFovDeg / 2) continue;
            double dist = Math.sqrt(vx * vx + vy * vy + vz * vz);
            if (dist > cfg.maxRangeIn) continue;
            double offNormal = Math.toDegrees(Math.acos(vz / dist));
            if (offNormal > cfg.maxOffNormalDeg) continue;
            double px = cfg.tagSizeIn * Math.cos(Math.toRadians(offNormal)) * fpx / dist;
            if (px < cfg.minTagPx) continue;
            tx += rng.nextGaussian() * cfg.txNoiseDeg;
            double pn = cfg.poseNoiseFrac * dist;   // 3D position from one small tag is noisy
            Position pos = new Position(DistanceUnit.INCH, X + rng.nextGaussian() * pn, Ydown + rng.nextGaussian() * pn,
                    Z + rng.nextGaussian() * pn, 0).toUnit(DistanceUnit.METER);
            out.add(new LLResultTypes.FiducialResult((int) tg[0], tx, ty, new Pose3D(pos, new YawPitchRollAngles(0, 0, 0))));
        }
        return out;
    }

    void warn(String s) { if (!warnings.contains(s)) warnings.add(s); }
    static double round(double v) { return Double.isNaN(v) ? Double.NaN : Math.round(v * 100) / 100.0; }

    // ------------------------------------------------------------------ devices
    class SimMotor implements DcMotorEx {
        final int mount;
        double power; Direction dir = Direction.FORWARD; RunMode mode = RunMode.RUN_WITHOUT_ENCODER;
        ZeroPowerBehavior zpb = ZeroPowerBehavior.BRAKE; int target;
        SimMotor(int mount) { this.mount = mount; }
        int dirSign() { return dir == Direction.FORWARD ? 1 : -1; }
        double logical() { return power; }
        double physical() { return power * dirSign() * mount; }
        public void setDirection(Direction d) { dir = d; }
        public Direction getDirection() { return dir; }
        public void setPower(double p) { power = Math.max(-1, Math.min(1, p)); }
        public double getPower() { return power; }
        int wheel() { return this == fl ? 0 : this == fr ? 1 : this == bl ? 2 : this == br ? 3 : -1; }
        public void setMode(RunMode m) {
            if (m == RunMode.STOP_AND_RESET_ENCODER && this == turret) turretEncoderZero = turretTicks;
            if (m == RunMode.STOP_AND_RESET_ENCODER && wheel() >= 0) wheelZero[wheel()] = wheelIn[wheel()];
            mode = m;
        }
        public RunMode getMode() { return mode; }
        public void setZeroPowerBehavior(ZeroPowerBehavior z) { zpb = z; }
        public ZeroPowerBehavior getZeroPowerBehavior() { return zpb; }
        public void setTargetPosition(int pos) { target = pos * dirSign() * mount; }
        public int getTargetPosition() { return target * dirSign() * mount; }
        public boolean isBusy() {
            if (this == turret) return Math.abs(target + turretEncoderZero - turretTicks) > 10;
            int wi = wheel();
            if (wi >= 0 && mode == RunMode.RUN_TO_POSITION) return Math.abs(target - (wheelIn[wi] - wheelZero[wi]) * cfg.driveTicksPerIn) > 5;
            return false;
        }
        public int getCurrentPosition() {
            if (this == turret) return (int) Math.round((turretTicks - turretEncoderZero) * dirSign() * mount);
            int wi = wheel();
            if (wi >= 0) return cfg.driveEncodersWork ? (int) Math.round((wheelIn[wi] - wheelZero[wi]) * cfg.driveTicksPerIn * dirSign() * mount) : 0;
            return 0;
        }
        public double getVelocity() {
            if (this == shooter) return flyTps * dirSign() * mount;
            if (this == turret) return turretVel * dirSign() * mount;
            return 0;
        }
        public void setVelocity(double v) { }
    }

    class SimServo implements Servo {
        double cmd, pos;
        SimServo(double start) { cmd = start; pos = start; }
        public void setPosition(double p) { cmd = Math.max(0, Math.min(1, p)); }
        public double getPosition() { return cmd; }
        void move(double dt, double speed) {
            double d = cmd - pos, m = speed * dt;
            pos = Math.abs(d) <= m ? cmd : pos + Math.signum(d) * m;
        }
    }

    class SimLimelight extends Limelight3A {
        boolean started = false;
        @Override public void start() { started = true; }
        @Override public void stop() { started = false; }
        @Override public LLResult getLatestResult() {
            if (!started || lastFrameTime < 0) return null;
            long staleMs = Math.round((now() - lastFrameTime) * 1000 + cfg.latencyMs);
            LLResult r = new LLResult(true, staleMs, Math.round(lastFrameTime * 1e9), new ArrayList<>(lastFrame));
            if (!lastFrame.isEmpty()) {
                Position p = new Position(DistanceUnit.INCH, x + rng.nextGaussian() * 1.0, y + rng.nextGaussian() * 1.0, 0, 0)
                        .toUnit(DistanceUnit.METER);
                r.setBotpose(new Pose3D(p, new YawPitchRollAngles(h, 0, 0)), lastFrame.size(), 1.2);
            }
            return r;
        }
    }

    /** Pinpoint: reports the true pose in whatever frame the code set with setPosition(). */
    class SimPinpoint extends com.qualcomm.hardware.gobilda.GoBildaPinpointDriver {
        double ox = 0, oy = 0, oh = 0;          // reported = R(dh) * (true - t0) + p0
        double t0x, t0y, t0h, dh = 0;
        SimPinpoint() { t0x = x; t0y = y; t0h = h; }
        double[] rep() {
            double a = Math.toRadians(dh), dx = x - t0x, dy = y - t0y;
            return new double[]{ox + dx * Math.cos(a) - dy * Math.sin(a) + rng.nextGaussian() * cfg.pinpointNoiseIn,
                    oy + dx * Math.sin(a) + dy * Math.cos(a) + rng.nextGaussian() * cfg.pinpointNoiseIn, h + dh};
        }
        @Override public void resetPosAndIMU() { setPosition(new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0)); }
        @Override public void setPosition(org.firstinspires.ftc.robotcore.external.navigation.Pose2D p) {
            t0x = x; t0y = y; t0h = h;
            ox = p.getX(DistanceUnit.INCH); oy = p.getY(DistanceUnit.INCH);
            dh = p.getHeading(AngleUnit.DEGREES) - h;
        }
        @Override public double getPosX(DistanceUnit u) { return u.toUnit(rep()[0], DistanceUnit.INCH); }
        @Override public double getPosY(DistanceUnit u) { return u.toUnit(rep()[1], DistanceUnit.INCH); }
        @Override public double getHeading(AngleUnit u) {
            double d = AngleUnit.normalizeDegrees(h + dh);
            return u == AngleUnit.DEGREES ? d : Math.toRadians(d);
        }
        @Override public double getVelX(DistanceUnit u) {
            double hr = Math.toRadians(h), a = Math.toRadians(dh);
            double fx = vF * Math.cos(hr) + vS * Math.sin(hr), fy = vF * Math.sin(hr) - vS * Math.cos(hr);
            return u.toUnit(fx * Math.cos(a) - fy * Math.sin(a), DistanceUnit.INCH);
        }
        @Override public double getVelY(DistanceUnit u) {
            double hr = Math.toRadians(h), a = Math.toRadians(dh);
            double fx = vF * Math.cos(hr) + vS * Math.sin(hr), fy = vF * Math.sin(hr) - vS * Math.cos(hr);
            return u.toUnit(fx * Math.sin(a) + fy * Math.cos(a), DistanceUnit.INCH);
        }
        @Override public double getHeadingVelocity(org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit u) {
            return u == org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit.DEGREES ? w : Math.toRadians(w);
        }
    }

    class SimImu implements IMU {
        public boolean initialize(Parameters p) { return true; }
        public void resetYaw() { imuZero = h; }
        public YawPitchRollAngles getRobotYawPitchRollAngles() {
            return new YawPitchRollAngles(AngleUnit.normalizeDegrees(h - imuZero), 0, 0);
        }
    }

    static class SimTelemetry implements Telemetry {
        String phase = "init";
        String result = "-";
        public Object addData(String caption, Object value) {
            if ("Phase".equals(caption)) phase = String.valueOf(value);
            if ("Result".equals(caption)) result = String.valueOf(value);
            return null;
        }
        public Object addData(String caption, String format, Object... args) {
            return addData(caption, (Object) String.format(format, args));
        }
        public boolean update() { SimWorld.get().loopTick(); return true; }
    }
}
