package zsim;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.*;

import java.io.FileWriter;
import java.lang.reflect.Field;
import java.util.*;

/**
 * Runs the real ZebrosAuto code against the fake robot.
 *   java zsim.Runner one  out.json [sim.key=value | auto.KEY=value ...]
 *   java zsim.Runner mc   out.json runs [overrides...]      (random variation each run)
 */
public class Runner {
    static double[] nominalEnd = null;
    static Class<?> autoClass = ZebrosAutoBase.class;   // whose public static fields auto.X=... sets

    static Class<?> baseFor(String a) {
        switch (a) {
            case "v4": return ZebrosAutoV4Base.class;
            case "odo": return ZebrosOdoAutoBase.class;
            case "autored": return AutoRed.class;
            case "teleop_odo": return ZebrosOdometryDriveTest.class;
            default: return ZebrosAutoBase.class;
        }
    }

    static LinearOpMode make(SimConfig cfg) {
        switch (cfg.auto) {
            case "v4": return cfg.red ? new ZebrosAutoV4Red() : new ZebrosAutoV4Blue();
            case "odo": return cfg.red ? new ZebrosOdoAutoRed() : new ZebrosOdoAutoBlue();
            case "autored": return new AutoRed();
            case "teleop_odo": return new ZebrosOdometryDriveTest();
            default: return cfg.red ? new ZebrosAutoRed() : new ZebrosAutoBlue();
        }
    }

    public static void main(String[] args) throws Exception {
        String mode = args[0], out = args[1];
        int idx = 2, runs = 1;
        if (mode.equals("mc")) runs = Integer.parseInt(args[idx++]);
        List<String> overrides = Arrays.asList(args).subList(idx, args.length);
        for (String o : overrides) if (o.startsWith("sim.auto=")) autoClass = baseFor(o.substring(9));

        Map<String, Object> autoDefaults = snapshotAuto();

        // A perfect run (no random variation) tells us where the robot is SUPPOSED to end up.
        restoreAuto(autoDefaults);
        SimConfig nom = new SimConfig();
        for (String o : overrides) apply(nom, o);
        nominalEnd = (double[]) runOnce(nom, false).get("finalPose");

        List<Map<String, Object>> results = new ArrayList<>();
        for (int i = 0; i < runs; i++) {
            restoreAuto(autoDefaults);
            SimConfig cfg = new SimConfig();
            cfg.seed = 1000 + i;
            for (String o : overrides) apply(cfg, o);
            if (mode.equals("mc")) cfg.randomize(new Random(cfg.seed * 7919));
            results.add(runOnce(cfg, mode.equals("one")));
        }
        try (FileWriter w = new FileWriter(out)) {
            w.write(toJson(mode.equals("one") ? results.get(0) : summarize(results)));
        }
    }

    /** Scripted drivers for the TeleOp tests. t = seconds since START. */
    static java.util.function.BiConsumer<Double, Object> script(String name) {
        if (name == null || name.isEmpty()) return null;
        return (t, om) -> {
            LinearOpMode op = (LinearOpMode) om;
            com.qualcomm.robotcore.hardware.Gamepad g1 = op.gamepad1, g2 = op.gamepad2;
            g1.left_stick_x = 0; g1.left_stick_y = 0; g1.right_stick_x = 0;
            g1.x = false; g1.y = false; g1.back = false; g2.back = false;
            boolean tap = t >= 0.2 && t < 0.3;
            switch (name) {
                case "strafe": if (t >= 0.5 && t < 2.0) g1.left_stick_x = 1; break;
                case "strafe_nohold": g1.y = tap; if (t >= 0.5 && t < 2.0) g1.left_stick_x = 1; break;
                case "turn_release": if (t >= 0.5 && t < 1.2) g1.right_stick_x = 0.6f; break;
                case "bump": break;   // nothing pressed; sim.pushAtSec bumps the robot
                case "poshold_bump": g1.x = tap; break;
                case "field_centric":
                    g1.back = tap;
                    if (t >= 0.5 && t < 1.0) g1.right_stick_x = -0.6f;          // turn left
                    if (t >= 2.0 && t < 2.8) g1.left_stick_y = -1;               // push "forward"
                    break;
                case "turret_hold":
                    g2.back = tap;
                    if (t >= 0.5 && t < 0.9) g1.right_stick_x = 0.6f;           // turn right
                    break;
                default: throw new IllegalArgumentException("unknown teleScript " + name);
            }
        };
    }

    static void apply(SimConfig cfg, String o) throws Exception {
        String[] kv = o.split("=", 2);
        if (kv[0].startsWith("sim.")) cfg.set(kv[0].substring(4), kv[1]);
        else if (kv[0].startsWith("auto.")) setAuto(kv[0].substring(5), kv[1]);
        else throw new IllegalArgumentException(o);
    }

    static Map<String, Object> runOnce(SimConfig cfg, boolean keepSamples) {
        SimWorld world = new SimWorld(cfg);
        LinearOpMode auto = make(cfg);
        auto.hardwareMap = world.hw;
        auto.telemetry = world.tel;
        world.opMode = auto;
        world.driver = script(cfg.teleScript);
        String crash = null;
        try {
            auto.runOpMode();
        } catch (Throwable t) {
            crash = t.toString();
        }
        double returnedAt = world.matchTime();
        world.finishMatch();

        Map<String, Object> r = new LinkedHashMap<>();
        r.put("alliance", cfg.red ? "RED" : "BLUE");
        r.put("crash", crash);
        r.put("opModeReturnedAt", SimWorld.round(returnedAt));
        r.put("doneAt", SimWorld.round(crash == null && returnedAt < cfg.autoSec ? returnedAt : Double.NaN));
        r.put("result", world.tel.result);
        r.put("firstTagSeenAt", SimWorld.round(world.firstTagSeenAt));
        int good = 0, preGood = 0, total = world.launches.size();
        for (Map<String, Object> l : world.launches) {
            if ((Boolean) l.get("good")) {
                good++;
                if (String.valueOf(l.get("phase")).contains("preloads") || cfg.auto.equals("autored")) preGood++;
            }
        }
        r.put("launched", total);
        r.put("goodShots", good);
        r.put("goodPreloadShots", preGood);
        r.put("pickedUp", world.picked);
        r.put("leftInRobot", world.stored);
        r.put("finalPose", new double[]{SimWorld.round(world.x), SimWorld.round(world.y), SimWorld.round(world.h)});
        // AUTO points: TIP 20 (enough good preload shots), LEAVE 3, PARK 5 (ended close to the planned spot)
        boolean tip = preGood >= cfg.ballsToTip;
        boolean leave = Math.hypot(world.x - world.startXf, world.y - world.startYf) >= cfg.leaveMinIn;
        double endMiss = nominalEnd == null ? 0 : Math.hypot(world.x - nominalEnd[0], world.y - nominalEnd[1]);
        boolean park = crash == null && endMiss <= cfg.parkTolIn;
        r.put("tip", tip);
        r.put("leave", leave);
        r.put("park", park);
        r.put("endMissIn", SimWorld.round(endMiss));
        r.put("points", (tip ? 20 : 0) + (leave ? 3 : 0) + (park ? 5 : 0));
        r.put("warnings", world.warnings);
        r.put("launches", world.launches);
        r.put("phases", world.phases);
        if (keepSamples) r.put("samples", world.samples);
        return r;
    }

    @SuppressWarnings("unchecked")
    static Map<String, Object> summarize(List<Map<String, Object>> rs) {
        int n = rs.size(), crashes = 0, all4pre = 0, anyPre = 0, cycle2 = 0, early = 0, hive = 0, notDone = 0;
        int tips = 0, leaves = 0, parks = 0, pts = 0, noTag = 0;
        Map<String, Integer> resultCounts = new TreeMap<>();
        List<Double> done = new ArrayList<>(), aim = new ArrayList<>(), spd = new ArrayList<>(), miss = new ArrayList<>();
        List<Double> ptsList = new ArrayList<>(), goodPre = new ArrayList<>();
        int good = 0, launched = 0;
        for (Map<String, Object> r : rs) {
            if (r.get("crash") != null) crashes++;
            resultCounts.merge(String.valueOf(r.get("result")), 1, Integer::sum);
            if ((Boolean) r.get("tip")) tips++;
            if ((Boolean) r.get("leave")) leaves++;
            if ((Boolean) r.get("park")) parks++;
            pts += (Integer) r.get("points");
            ptsList.add((double) (Integer) r.get("points"));
            goodPre.add((double) (Integer) r.get("goodPreloadShots"));
            miss.add((Double) r.get("endMissIn"));
            if ((Integer) r.get("launched") == 0) noTag++;
            int pre = (Integer) r.get("goodPreloadShots");
            if (pre == 4) all4pre++;
            if (pre > 0) anyPre++;
            good += (Integer) r.get("goodShots");
            launched += (Integer) r.get("launched");
            boolean c2 = false;
            for (Map<String, Object> l : (List<Map<String, Object>>) r.get("launches")) {
                if (String.valueOf(l.get("phase")).contains("cycle 2")) c2 = true;
                double a = (Double) l.get("aimErrDeg");
                if (!Double.isNaN(a)) aim.add(Math.abs(a));
                spd.add(Math.abs((Double) l.get("speedErrPct")));
            }
            if (c2) cycle2++;
            for (String w : (List<String>) r.get("warnings")) {
                if (w.contains("not while shooting")) early++;
                if (w.contains("HIVE")) hive++;
            }
            double d = (Double) r.get("doneAt");
            if (Double.isNaN(d)) notDone++; else done.add(d);
        }
        Map<String, Object> s = new LinkedHashMap<>();
        s.put("runs", n);
        s.put("avgAutoPoints", SimWorld.round(pts / (double) n));
        Collections.sort(ptsList);
        s.put("points_p5", ptsList.get((int) Math.floor(n * 0.05)));
        double gp = 0; for (double g : goodPre) gp += g;
        s.put("avgGoodPreloads", SimWorld.round(gp / n));
        s.put("tipRate", SimWorld.round(tips / (double) n));
        s.put("parkRate", SimWorld.round(parks / (double) n));
        s.put("leaveRate", SimWorld.round(leaves / (double) n));
        s.put("runsNoShots", noTag);
        s.put("results", resultCounts);
        s.put("nominalEnd", nominalEnd);
        s.put("endMissIn_p50_p95_max", pct(miss));
        s.put("crashes", crashes);
        s.put("runsAll4PreloadsGood", all4pre);
        s.put("runsAnyPreloadGood", anyPre);
        s.put("goodShots", good);
        s.put("launched", launched);
        s.put("runsWithEarlyLaunch", early);
        s.put("runsTouchingHive", hive);
        s.put("runsNotFinishedPark", notDone);
        s.put("parkDoneAt_p50_p95_max", pct(done));
        s.put("aimErrDeg_p50_p95_max", pct(aim));
        s.put("speedErrPct_p50_p95_max", pct(spd));
        List<Map<String, Object>> worst = new ArrayList<>();
        for (Map<String, Object> r : rs) {
            if (((Integer) r.get("points") < 28) && worst.size() < 5) {
                Map<String, Object> w = new LinkedHashMap<>(r);
                w.remove("phases");
                worst.add(w);
            }
        }
        s.put("examplesOfMisses", worst);
        return s;
    }

    static double[] pct(List<Double> v) {
        if (v.isEmpty()) return new double[0];
        Collections.sort(v);
        return new double[]{SimWorld.round(v.get(v.size() / 2)), SimWorld.round(v.get((int) Math.min(v.size() - 1, Math.floor(v.size() * 0.95)))), SimWorld.round(v.get(v.size() - 1))};
    }

    // --- read/write the auto's public static tuning fields
    static Map<String, Object> snapshotAuto() throws Exception {
        Map<String, Object> m = new HashMap<>();
        for (Field f : autoClass.getFields()) {
            if (!java.lang.reflect.Modifier.isStatic(f.getModifiers())) continue;
            Object v = f.get(null);
            if (v instanceof int[]) v = ((int[]) v).clone();
            if (v instanceof double[][]) { double[][] a = (double[][]) v, c = new double[a.length][]; for (int i = 0; i < a.length; i++) c[i] = a[i].clone(); v = c; }
            m.put(f.getName(), v);
        }
        return m;
    }

    static void restoreAuto(Map<String, Object> m) throws Exception {
        for (Map.Entry<String, Object> e : m.entrySet()) {
            Field f = autoClass.getField(e.getKey());
            if (java.lang.reflect.Modifier.isFinal(f.getModifiers())) continue;
            Object v = e.getValue();
            if (v instanceof int[]) v = ((int[]) v).clone();
            if (v instanceof double[][]) { double[][] a = (double[][]) v, c = new double[a.length][]; for (int i = 0; i < a.length; i++) c[i] = a[i].clone(); v = c; }
            f.set(null, v);
        }
    }

    static void setAuto(String key, String value) throws Exception {
        Field f = autoClass.getField(key);
        Class<?> t = f.getType();
        if (t == double.class) f.setDouble(null, Double.parseDouble(value));
        else if (t == int.class) f.setInt(null, Integer.parseInt(value));
        else if (t == long.class) f.setLong(null, Long.parseLong(value));
        else if (t == boolean.class) f.setBoolean(null, Boolean.parseBoolean(value));
        else if (t == String.class) f.set(null, value);
        else if (t == int[].class) {
            String[] p = value.isEmpty() ? new String[0] : value.split(",");
            int[] a = new int[p.length];
            for (int i = 0; i < p.length; i++) a[i] = Integer.parseInt(p[i].trim());
            f.set(null, a);
        } else throw new IllegalArgumentException("can't set " + key);
    }

    // --- tiny JSON writer
    @SuppressWarnings("unchecked")
    static String toJson(Object o) {
        if (o == null) return "null";
        if (o instanceof String) return "\"" + ((String) o).replace("\\", "\\\\").replace("\"", "\\\"") + "\"";
        if (o instanceof Double) { double d = (Double) o; return Double.isNaN(d) || Double.isInfinite(d) ? "null" : String.valueOf(d); }
        if (o instanceof Number || o instanceof Boolean) return String.valueOf(o);
        if (o instanceof double[]) { StringBuilder b = new StringBuilder("["); double[] a = (double[]) o; for (int i = 0; i < a.length; i++) { if (i > 0) b.append(','); b.append(toJson(a[i])); } return b.append(']').toString(); }
        if (o instanceof Object[]) return toJson(Arrays.asList((Object[]) o));
        if (o instanceof Map) {
            StringBuilder b = new StringBuilder("{"); boolean first = true;
            for (Map.Entry<String, Object> e : ((Map<String, Object>) o).entrySet()) { if (!first) b.append(','); first = false; b.append(toJson(e.getKey())).append(':').append(toJson(e.getValue())); }
            return b.append('}').toString();
        }
        if (o instanceof Collection) {
            StringBuilder b = new StringBuilder("["); boolean first = true;
            for (Object e : (Collection<Object>) o) { if (!first) b.append(','); first = false; b.append(toJson(e)); }
            return b.append(']').toString();
        }
        return toJson(String.valueOf(o));
    }
}
