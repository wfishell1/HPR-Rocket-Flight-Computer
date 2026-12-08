// Drives OpenRocket's own library (the OpenRocket 24.12 jar) from the command line: load a
// rocket design, run its simulation with chosen launch conditions, export the flight with
// OpenRocket's CSV exporter (the same one as the app's Plot/Export > Export), and save designs.
//
//   java -cp OpenRocket-24.12.jar OrTool.java info <rocket.ork>
//   java -cp OpenRocket-24.12.jar OrTool.java run  <rocket.ork> <sim#> <out.csv> [wind m/s] [rod angle deg] [rod length m]
//   java -cp OpenRocket-24.12.jar OrTool.java copy <in.ork> <out.ork>
//   java -cp OpenRocket-24.12.jar OrTool.java single <in.ork> <stage to keep> <out.ork> <rocket name>
//       keep one stage of a multi-stage design: remove the others, light its motor at launch
//
// All physics, motors, and file formats are OpenRocket's.

import com.google.inject.Guice;
import com.google.inject.Injector;
import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.document.StorageOptions;
import info.openrocket.core.file.CSVExport;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.openrocket.OpenRocketSaver;
import info.openrocket.core.logging.ErrorSet;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.motor.IgnitionEvent;
import info.openrocket.core.motor.MotorConfiguration;
import info.openrocket.core.rocketcomponent.MotorMount;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.simulation.FlightDataBranch;
import info.openrocket.core.simulation.FlightDataType;
import info.openrocket.core.simulation.SimulationOptions;
import info.openrocket.core.startup.Application;
import info.openrocket.core.startup.CoreModule;
import info.openrocket.core.unit.Unit;

import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;

public class OrTool {

    static void startOpenRocket() {
        CoreModule core = new CoreModule();
        Injector injector = Guice.createInjector(core, new PluginModule());
        Application.setInjector(injector);
        core.startLoader(); // motor and component databases
    }

    static OpenRocketDocument load(String path) throws Exception {
        return new GeneralRocketLoader(new File(path)).load();
    }

    static void info(String path) throws Exception {
        OpenRocketDocument doc = load(path);
        System.out.println("Rocket: " + doc.getRocket().getName());
        for (RocketComponent c : doc.getRocket().getChildren()) {
            if (c instanceof AxialStage) System.out.println("  stage: " + c.getName());
        }
        for (int i = 0; i < doc.getSimulationCount(); i++) {
            Simulation s = doc.getSimulation(i);
            SimulationOptions o = s.getOptions();
            System.out.printf("  sim %d: %s | wind %.2f m/s, rod %.1f deg, rod length %.2f m, config %s%n", i, s.getName(),
                    o.getWindSpeedAverage(), Math.toDegrees(o.getLaunchRodAngle()), o.getLaunchRodLength(),
                    s.getActiveConfiguration().getName());
        }
    }

    static void run(String path, int simIndex, String out, Double wind, Double rodAngleDeg, Double rodLength) throws Exception {
        OpenRocketDocument doc = load(path);
        Simulation sim = doc.getSimulation(simIndex);
        SimulationOptions o = sim.getOptions();
        if (wind != null) o.setWindSpeedAverage(wind);
        if (rodAngleDeg != null) o.setLaunchRodAngle(Math.toRadians(rodAngleDeg));
        if (rodLength != null) o.setLaunchRodLength(rodLength);
        sim.simulate();
        FlightDataBranch branch = sim.getSimulatedData().getBranch(0);
        List<FlightDataType> types = new ArrayList<>();
        List<Unit> units = new ArrayList<>();
        for (FlightDataType t : branch.getTypes()) {
            types.add(t);
            units.add(t.getUnitGroup().getDefaultUnit());
        }
        try (OutputStream os = new FileOutputStream(out)) {
            // same choices as the app's export dialog: comma separated, simulation description,
            // field descriptions, and flight events as comments
            CSVExport.exportCSV(os, sim, branch, types.toArray(new FlightDataType[0]), units.toArray(new Unit[0]),
                    ",", 4, false, "#", true, true, true);
        }
        System.out.printf("%s: sim '%s', wind %.2f m/s, rod %.1f deg, rod %.2f m, apogee %.1f m, max velocity %.1f m/s%n", out,
                sim.getName(), o.getWindSpeedAverage(), Math.toDegrees(o.getLaunchRodAngle()), o.getLaunchRodLength(),
                sim.getSimulatedData().getMaxAltitude(), sim.getSimulatedData().getMaxVelocity());
    }

    static void save(OpenRocketDocument doc, String out) throws Exception {
        try (OutputStream os = new FileOutputStream(out)) {
            new OpenRocketSaver().save(os, doc, new StorageOptions(), new WarningSet(), new ErrorSet());
        }
        System.out.println("saved " + out);
    }

    /** One stage of a multi-stage design, flying on its own motor from the pad. */
    static void single(String in, String keep, String out, String name) throws Exception {
        OpenRocketDocument doc = load(in);
        var rocket = doc.getRocket();
        for (RocketComponent c : new ArrayList<>(rocket.getChildren())) {
            if (c instanceof AxialStage && !c.getName().equals(keep)) {
                rocket.removeChild(c);
                System.out.println("removed stage " + c.getName());
            }
        }
        for (RocketComponent c : rocket.getAllChildren()) {
            if (c instanceof MotorMount mm) {
                mm.getDefaultMotorConfig().setIgnitionEvent(IgnitionEvent.LAUNCH);
                var it = mm.getMotorIterator();
                while (it.hasNext()) {
                    MotorConfiguration mc = it.next();
                    if (mc.getMotor() != null) {
                        mc.setIgnitionEvent(IgnitionEvent.LAUNCH);
                        System.out.println("motor " + mc.getMotor().getDesignation() + " in " + c.getName() + ": ignition at launch");
                    }
                }
            }
        }
        rocket.setName(name);
        save(doc, out);
    }

    static Double opt(String[] a, int i) {
        return a.length > i ? Double.valueOf(a[i]) : null;
    }

    public static void main(String[] a) throws Exception {
        startOpenRocket();
        switch (a[0]) {
            case "info" -> info(a[1]);
            case "run" -> run(a[1], Integer.parseInt(a[2]), a[3], opt(a, 4), opt(a, 5), opt(a, 6));
            case "copy" -> save(load(a[1]), a[2]);
            case "single" -> single(a[1], a[2], a[3], a[4]);
            default -> throw new IllegalArgumentException("unknown command " + a[0]);
        }
        System.exit(0);
    }
}
