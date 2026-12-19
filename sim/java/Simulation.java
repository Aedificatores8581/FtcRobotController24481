package desktop;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.opmodes.tests.pedroautos.RedAudienceRaydensTest;
import org.firstinspires.ftc.teamcode.opmodes.tests.pedroautos.RedAudienceUnderHiveTest;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

import static java.lang.Math.*;

/** One fresh JVM per run. Only sensors, motors and elapsed time are virtual. */
public class Simulation implements Drivetrain, Localizer {
    private final Map<String, Double> options = new HashMap<>();
    private final RedAudienceRaydensTest auto;
    private final int loop;
    private final double dt, response, maxForward, maxStrafe, maxTurn, driftX, driftY, scale;
    private MotionState reported = MotionState.zero();
    private Pose physical;
    private Twist speed = Twist.zero();
    private DrivePowers command = DrivePowers.zero();
    private boolean spinning, feeding, collecting;
    private double barPower;
    private int feeds;

    private double get(String name, double initial) {
        return options.getOrDefault(name, initial);
    }

    private Simulation(String[] args) throws Exception {
        for (String entry : args) {
            String[] pair = entry.split("=", 2);
            options.put(pair[0], Double.parseDouble(pair[1]));
        }
        auto = get("under", 1) == 1 ? new RedAudienceUnderHiveTest() : new RedAudienceRaydensTest();
        loop = (int)get("loop", 10);
        if (loop < 5 || loop > 50) throw new IllegalArgumentException("Invalid control period");
        dt = loop / 1000.0;
        response = 1 - exp(-dt * 1000 / get("lag", 80));
        var config = Constants.foresightConfig;
        maxForward = config.maxAchievableForwardVelocity.get() * get("forward", 100) / 100;
        maxStrafe = config.maxAchievableStrafeVelocity.get() * get("strafe", 100) / 100;
        maxTurn = toRadians(get("turn", 300));
        driftX = get("driftX", 0);
        driftY = get("driftY", 0);
        scale = get("odo", 100) / 100;
        if (options.containsKey("headingP")) config.headingFeedback.set(Controller.proportional(options.get("headingP")));
        if (options.containsKey("limit")) config.maxPathSpeed.set(options.get("limit") / 100);

        LauncherConfig.PEDRO_FEED_SECONDS = get("feed", LauncherConfig.PEDRO_FEED_SECONDS);
        LauncherConfig.PEDRO_SPINUP_SECONDS = get("spin", LauncherConfig.PEDRO_SPINUP_SECONDS);
        LauncherConfig.PEDRO_SETTLE_MS = get("settle", LauncherConfig.PEDRO_SETTLE_MS);
        LauncherConfig.PEDRO_HEADING_TOLERANCE_DEG = get("headingTol", LauncherConfig.PEDRO_HEADING_TOLERANCE_DEG);
        LauncherConfig.PEDRO_POSITION_TOLERANCE_IN = get("posTol", LauncherConfig.PEDRO_POSITION_TOLERANCE_IN);
        LauncherConfig.PEDRO_FLOWER_TRAVEL_SEC = get("travel", LauncherConfig.PEDRO_FLOWER_TRAVEL_SEC);
        LauncherConfig.PEDRO_PARK_RESERVE_SEC = get("directReserve", LauncherConfig.PEDRO_PARK_RESERVE_SEC);
        LauncherConfig.PEDRO_UNDER_HIVE_PARK_RESERVE_SEC = get("underReserve", LauncherConfig.PEDRO_UNDER_HIVE_PARK_RESERVE_SEC);
        LauncherConfig.FLOWER_FRONT_REACH_IN = get("reach", LauncherConfig.FLOWER_FRONT_REACH_IN);
        LauncherConfig.FLOWER_APPROACH_IN_PER_SEC = get("push", LauncherConfig.FLOWER_APPROACH_IN_PER_SEC);
        LauncherConfig.FLOWER_COLLECT_MS = get("collect", LauncherConfig.FLOWER_COLLECT_MS);
        LauncherConfig.FLOWER_LOWER_MS = get("lower", LauncherConfig.FLOWER_LOWER_MS);
        LauncherConfig.FLOWER_RAISE_MS = get("raise", LauncherConfig.FLOWER_RAISE_MS);
        barPower = -abs(LauncherConfig.FLOWER_HOLD_POWER);
        // All overrides affect this process only. No robot files or persistent settings change.
        Pose shot = (Pose)field("farShot").get(auto);
        field("farShot").set(auto, new Pose(get("shotX",shot.x()), get("shotY",shot.y()), shot.heading()));
        Pose stage = (Pose)field("flowerStage").get(auto);
        field("flowerStage").set(auto, stage.withY(get("stage",stage.y())));
    }

    private Field field(String key) throws ReflectiveOperationException {
        Field f = RedAudienceRaydensTest.class.getDeclaredField(key);
        f.setAccessible(true);
        return f;
    }

    public static Command waitMs(double ms) {
        ElapsedTime clock = new ElapsedTime();
        return new CommandBuilder().setStart(clock::reset).setDone(() -> clock.milliseconds() >= ms);
    }

    public void reset() { setPose(Pose.zero()); }
    public MotionState state() { return reported; }
    public void setPose(Pose pose) {
        reported = MotionState.ofTwist(pose, Twist.zero());
        physical = new Pose(pose.x()+get("startX",0), pose.y()+get("startY",0), pose.heading()+toRadians(get("startH",0)));
    }
    public void drive(DrivePowers powers, boolean manual) { command = powers; }
    public void stop() { command = DrivePowers.zero(); }
    public void stop(boolean brake) { stop(); }
    public Map<String,Object> debug() { return Map.of(); }
    public double interpolateVelocity(double f, double s, double angle) {
        return 1 / (abs(cos(angle)) / f + abs(sin(angle)) / s);
    }

    // Largest additional command that keeps each mecanum wheel within [-1,1].
    public double maxScaling(DrivePowers fixed, DrivePowers extra) {
        double k = 1;
        for (int x=-1; x<=1; x+=2) for (int y=-1; y<=1; y+=2) {
            double a = fixed.forward() + x*fixed.strafe() + y*fixed.turn();
            double b = extra.forward() + x*extra.strafe() + y*extra.turn();
            if (abs(b)<1e-9) continue;
            for (int sign=-1; sign<=1; sign+=2) {
                double bound = (sign-a)/b;
                if (bound>=0) k = min(k,bound);
            }
        }
        return k;
    }

    public void update() {
        double k = max(1,abs(command.forward())+abs(command.strafe())+abs(command.turn()));
        Twist desired = new Twist(command.forward()*maxForward/k, command.strafe()*maxStrafe/k, command.turn()*maxTurn/k);
        speed = speed.plus(desired.minus(speed).times(response));
        physical = physical.exp(speed, dt);
        // A residual offset produces translation proportional to angular displacement.
        Twist sensed = new Twist(speed.vx*scale + speed.omega*driftX, speed.vy*scale + speed.omega*driftY, speed.omega);
        reported = MotionState.ofTwist(pose().exp(sensed,dt),sensed);
    }

    private void run() throws Exception {
        Follower follower = new Follower(this,this,new Foresight(Constants.foresightConfig));
        setPose((Pose)field("start").get(auto));
        field("follower").set(auto,follower);
        field("intake").set(auto,new Intake(null,null) {
            public void on() { collecting=true; }
            public void off() { collecting=false; }
        });
        field("launcher").set(auto,new Launcher(null,null) {
            final ElapsedTime timer=new ElapsedTime();
            public void spinUp() { timer.reset(); spinning=true; }
            public double spinSeconds() { return timer.seconds(); }
            public void feed() { feeds++; feeding=true; }
            public void retractFeeder() { feeding=false; }
            public void stopFlywheel() { spinning=false; }
        });
        int vision = (int)get("vision",0);
        field("vision").set(auto,new Vision(null,null) {
            public boolean isHiveTipped(int lo,int hi) { return vision!=1 && lo==34 && hi==37; }
            public double cellElevationDegrees(int lo,int hi) {
                if (lo!=30 || hi!=33 || vision==1 || (vision==2 && feeds>=2)) return Double.NaN;
                return vision==3 && feeds>=2 ? 12 : 3;
            }
        });
        field("flower").set(auto,Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (obj,method,args)->{
                    if (method.getName().equals("setPower")) barPower=(double)args[0];
                    return null;
                }));
        Field step=field("stepName"), score=field("scoreStatus"), park=field("parkStatus");
        Command routine = auto.autoRoutine();
        routine.start();
        StringBuilder out = new StringBuilder();
        for (ElapsedTime.now=0; ElapsedTime.now<RobotConstants.AUTO_PERIOD_SECONDS*1000; ElapsedTime.now+=loop) {
            follower.update(dt);
            routine.execute();
            int flags=(spinning?1:0) | (feeding?2:0) | (collecting?4:0);
            out.append(ElapsedTime.now).append('\t').append(physical.x()).append('\t').append(physical.y())
                    .append('\t').append(toDegrees(physical.heading())).append('\t').append(pose().x())
                    .append('\t').append(pose().y()).append('\t').append(toDegrees(pose().heading()))
                    .append('\t').append(speed.linSpeed()).append('\t').append(flags).append('\t').append(barPower)
                    .append('\t').append(step.get(auto)).append('\t').append(score.get(auto)).append('\t').append(park.get(auto)).append('\n');
            if (routine.done()) break;
        }
        System.out.print(out);
    }

    public static void main(String[] args) throws Exception { new Simulation(args).run(); }
}
