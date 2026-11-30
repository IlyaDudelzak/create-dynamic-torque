package com.dynamictorque.config;

import com.dynamictorque.physics.GeneratorTorqueCurve;
import com.dynamictorque.physics.RotationalSolver;
import net.neoforged.neoforge.common.ModConfigSpec;

public final class DynamicTorqueConfig {
    public static final ModConfigSpec SERVER_SPEC;
    public static final Server SERVER;

    public static final ModConfigSpec CLIENT_SPEC;
    public static final Client CLIENT;

    static {
        ModConfigSpec.Builder serverBuilder = new ModConfigSpec.Builder();
        SERVER = new Server(serverBuilder);
        SERVER_SPEC = serverBuilder.build();

        ModConfigSpec.Builder clientBuilder = new ModConfigSpec.Builder();
        CLIENT = new Client(clientBuilder);
        CLIENT_SPEC = clientBuilder.build();
    }

    private DynamicTorqueConfig() {
    }

    public static boolean isSmoothRotationFixEnabled() {
        return CLIENT_SPEC.isLoaded() && CLIENT.enableSmoothRotationFix.get();
    }

    public static boolean isGogglesOverlayEnabled() {
        return !CLIENT_SPEC.isLoaded() || CLIENT.enableGogglesOverlay.get();
    }

    public static final class Client {
        public final ModConfigSpec.BooleanValue enableSmoothRotationFix;
        public final ModConfigSpec.BooleanValue enableGogglesOverlay;

        Client(ModConfigSpec.Builder b) {
            b.push("visuals");
            enableSmoothRotationFix = b.comment(
                    "Prevents visual angle-snapping / flickering on rotating shafts, cogwheels, flywheels, and " +
                    "Create: Aeronautics bearings when rotational speed changes dynamically on the server.")
                    .define("enableSmoothRotationFix", true);
            enableGogglesOverlay = b.comment(
                    "Show Dynamic Torque details (torque in pN*m, angular mass in kpg*m^2, shaft load %, analog clutch stats) in Engineer's Goggles.")
                    .define("enableGogglesOverlay", true);
            b.pop();
        }
    }

    public static GeneratorTorqueCurve createTorqueCurve() {
        return new GeneratorTorqueCurve(
                SERVER.lowSpeedTorqueMultiplier.get(),
                SERVER.stallSpeedRatio.get(),
                SERVER.zeroTorqueSpeedRatio.get(),
                SERVER.overspeedBrakeMultiplier.get()
        );
    }

    public static RotationalSolver.SolverConfig createSolverConfig() {
        return new RotationalSolver.SolverConfig(
                SERVER.solverSubsteps.get(),
                SERVER.minNetworkInertia.get(),
                SERVER.stopThresholdRpm.get(),
                SERVER.maxNetworkRpm.get(),
                SERVER.aeroDragCoefficient.get(),
                SERVER.gearStepEfficiency.get()
        );
    }

    public static final class Server {
        // General
        public final ModConfigSpec.BooleanValue enabled;
        public final ModConfigSpec.BooleanValue useSegmentedDrivetrainSolver;
        public final ModConfigSpec.DoubleValue reducerNaturalFreqRadSec;

        // Generator curve
        public final ModConfigSpec.DoubleValue lowSpeedTorqueMultiplier;
        public final ModConfigSpec.DoubleValue stallSpeedRatio;
        public final ModConfigSpec.DoubleValue zeroTorqueSpeedRatio;
        public final ModConfigSpec.DoubleValue overspeedBrakeMultiplier;

        // Solver & consumers
        public final ModConfigSpec.IntValue solverSubsteps;
        public final ModConfigSpec.DoubleValue minNetworkInertia;
        public final ModConfigSpec.DoubleValue stopThresholdRpm;
        public final ModConfigSpec.DoubleValue maxNetworkRpm;
        public final ModConfigSpec.DoubleValue aeroDragCoefficient;
        public final ModConfigSpec.DoubleValue gearStepEfficiency;
        public final ModConfigSpec.DoubleValue baseBearingFriction;
        public final ModConfigSpec.DoubleValue idleConsumerTorqueFactor;
        public final ModConfigSpec.DoubleValue pressImpactTorqueMultiplier;

        // Speed Controller (Asymmetric CVT)
        public final ModConfigSpec.DoubleValue cvtMaxOverdriveRatio;
        public final ModConfigSpec.DoubleValue cvtMinUnderdriveRatio;

        // Shaft breaking (unified limit, no material tiers, safe for existing bases)
        public final ModConfigSpec.BooleanValue enableShaftShearing;
        public final ModConfigSpec.DoubleValue maxShaftTorquePNm;
        public final ModConfigSpec.IntValue shearGraceTicks;
        public final ModConfigSpec.BooleanValue enableOverspeedBreak;
        public final ModConfigSpec.DoubleValue maxConnectSpeedDiffRpm;

        // Fluid Clutch
        public final ModConfigSpec.DoubleValue fluidClutchMaxTorquePNm;
        public final ModConfigSpec.DoubleValue fluidClutchViscousGain;

        // Network sync
        public final ModConfigSpec.IntValue syncIntervalTicks;
        public final ModConfigSpec.DoubleValue syncSpeedThresholdRpm;

        // Create: Aeronautics integration
        public final ModConfigSpec.BooleanValue enableAeronauticsIntegration;
        public final ModConfigSpec.DoubleValue propellerAeroDragFactor;
        public final ModConfigSpec.DoubleValue swivelInertiaScale;
        public final ModConfigSpec.DoubleValue wheelLoadTorqueScale;
        public final ModConfigSpec.BooleanValue enableAeronauticsReactionTorque;

        Server(ModConfigSpec.Builder b) {
            b.push("general");
            enabled = b.comment("Enable Dynamic Torque & Inertia simulation across Create kinetic networks.")
                    .define("enabled", true);
            useSegmentedDrivetrainSolver = b.comment(
                    "EXPERIMENTAL: Splits each kinetic network into independent 1:1 physical shaft/gearbox segments " +
                    "coupled only across speed-changing reducers (Large<->Small cogs, Speed Controller), analog Clutches, and SwivelBearings. " +
                    "Disable to use the classic rigid-network solver.")
                    .define("useSegmentedDrivetrainSolver", false);
            reducerNaturalFreqRadSec = b.comment(
                    "Coupling stiffness frequency (rad/s) across speed-changing reducers when useSegmentedDrivetrainSolver is enabled (higher = stiffer).")
                    .defineInRange("reducerNaturalFreqRadSec", 22.0, 4.0, 80.0);
            b.pop();

            b.push("generator_curve");
            lowSpeedTorqueMultiplier = b.comment(
                    "Torque multiplier when a generator runs at 0.5x its normal vanilla speed (default 1.8). " +
                    "Clamped to [1.0, 2.0] so peak power stays at nominal speed without free-energy exploits.")
                    .defineInRange("lowSpeedTorqueMultiplier", 1.8, 1.0, 2.0);
            stallSpeedRatio = b.comment(
                    "Speed ratio (omega / omega_0) at or below which generator torque clamps to max (default 0.25). " +
                    "Prevents division by zero on cold start.")
                    .defineInRange("stallSpeedRatio", 0.25, 0.05, 0.9);
            zeroTorqueSpeedRatio = b.comment(
                    "Speed ratio (omega / omega_0) at which an unloaded generator produces 0 torque (default 2.0). " +
                    "Above this speed the generator acts as a brake.")
                    .defineInRange("zeroTorqueSpeedRatio", 2.0, 1.1, 4.0);
            overspeedBrakeMultiplier = b.comment(
                    "Braking torque slope multiplier when a generator is spun faster than zeroTorqueSpeedRatio.")
                    .defineInRange("overspeedBrakeMultiplier", 1.0, 0.1, 5.0);
            b.pop();

            b.push("solver_and_consumers");
            solverSubsteps = b.comment("Semi-implicit physics substeps per server tick (higher = smoother/more accurate).")
                    .defineInRange("solverSubsteps", 4, 1, 16);
            minNetworkInertia = b.comment("Minimum effective inertia (kpg*m^2) for a network to ensure stability.")
                    .defineInRange("minNetworkInertia", 0.5, 0.1, 100.0);
            stopThresholdRpm = b.comment("Speeds below this threshold (RPM) are treated as stopped for stiction & merging.")
                    .defineInRange("stopThresholdRpm", 0.05, 0.005, 2.0);
            maxNetworkRpm = b.comment("Maximum rotational speed (RPM) allowed on any block in a network.")
                    .defineInRange("maxNetworkRpm", 256.0, 32.0, 1024.0);
            aeroDragCoefficient = b.comment("Quadratic aerodynamic drag coefficient applied at high RPM.")
                    .defineInRange("aeroDragCoefficient", 0.002, 0.0, 1.0);
            gearStepEfficiency = b.comment("Mechanical efficiency per gear ratio change (1.0 = lossless).")
                    .defineInRange("gearStepEfficiency", 0.985, 0.5, 1.0);
            baseBearingFriction = b.comment("Small parasitic friction torque (pN*m) per kinetic block so coasting shafts stop.")
                    .defineInRange("baseBearingFriction", 0.04, 0.0, 10.0);
            idleConsumerTorqueFactor = b.comment(
                    "Fraction of nominal torque drawn by machines (press, mixer, saw, etc.) while idle (default 0.25 = 25%).")
                    .defineInRange("idleConsumerTorqueFactor", 0.25, 0.0, 1.0);
            pressImpactTorqueMultiplier = b.comment(
                    "Torque multiplier during an active Mechanical Press strike so flywheels meaningfully absorb impacts.")
                    .defineInRange("pressImpactTorqueMultiplier", 1.25, 1.0, 4.0);
            b.pop();

            b.push("speed_controller_cvt");
            cvtMaxOverdriveRatio = b.comment(
                    "Maximum speed-up ratio allowed by Rotation Speed Controller (e.g., 4.0 prevents turning 1 RPM into 256 RPM).")
                    .defineInRange("cvtMaxOverdriveRatio", 4.0, 1.0, 32.0);
            cvtMinUnderdriveRatio = b.comment(
                    "Minimum speed-down ratio allowed by Rotation Speed Controller (default 1/256 allows 256 RPM -> 1 RPM).")
                    .defineInRange("cvtMinUnderdriveRatio", 1.0 / 256.0, 1.0 / 512.0, 1.0);
            b.pop();

            b.push("shaft_shearing_and_connections");
            enableShaftShearing = b.comment(
                    "Break shafts when transmitted torque exceeds the unified maxShaftTorquePNm limit (prevents 1:256 exploits).")
                    .define("enableShaftShearing", true);
            maxShaftTorquePNm = b.comment(
                    "Unified maximum torque (pN*m) any shaft/gear can carry before shearing. " +
                    "High default (8192 pN*m) keeps existing vanilla Create bases & multi-boiler steam plants safe.")
                    .defineInRange("maxShaftTorquePNm", 8192.0, 128.0, 1_000_000.0);
            shearGraceTicks = b.comment("Consecutive ticks above maxShaftTorquePNm before the overloaded shaft breaks.")
                    .defineInRange("shearGraceTicks", 5, 1, 100);
            enableOverspeedBreak = b.comment("If true, blocks spinning above maxNetworkRpm break from centrifugal force.")
                    .define("enableOverspeedBreak", false);
            maxConnectSpeedDiffRpm = b.comment(
                    "Maximum allowed speed difference (RPM) when rigidly connecting TWO ALREADY-RUNNING networks. " +
                    "Stopped unlocked networks can ALWAYS be connected safely.")
                    .defineInRange("maxConnectSpeedDiffRpm", 32.0, 1.0, 512.0);
            b.pop();

            b.push("analog_clutch");
            fluidClutchMaxTorquePNm = b.comment("Maximum torque capacity (pN*m) of vanilla create:clutch (scales quadratically with engagement e^2 so 1/15 gives delicate control for water wheels while 14/15 holds multi-boiler steam engines).")
                    .defineInRange("fluidClutchMaxTorquePNm", 8192.0, 16.0, 1_000_000.0);
            fluidClutchViscousGain = b.comment("Friction clamping stiffness (pN*m per rad/s of slip) for vanilla create:clutch (high value gives crisp dry-clutch grab with <1 RPM slip under load).")
                    .defineInRange("fluidClutchViscousGain", 6000.0, 1.0, 100_000.0);
            b.pop();

            b.push("networking");
            syncIntervalTicks = b.comment("Minimum server ticks between routine vanilla BlockEntity speed sync packets per spinning block.")
                    .defineInRange("syncIntervalTicks", 4, 1, 20);
            syncSpeedThresholdRpm = b.comment("Minimum RPM delta before sending a routine vanilla BlockEntity speed sync update.")
                    .defineInRange("syncSpeedThresholdRpm", 0.75, 0.05, 10.0);
            b.pop();

            b.push("aeronautics_compat");
            enableAeronauticsIntegration = b.comment(
                    "Enable Create: Aeronautics & Sable integration (Swivel Bearings, Propellers, Wheel Mounts, Torsion Springs, SubLevels).")
                    .define("enableAeronauticsIntegration", true);
            propellerAeroDragFactor = b.comment("Aerodynamic drag torque multiplier for Aeronautics Propeller Bearings.")
                    .defineInRange("propellerAeroDragFactor", 0.08, 0.0, 10.0);
            swivelInertiaScale = b.comment("Scale factor applied to attached Sable SubLevel inertia on Swivel Bearings.")
                    .defineInRange("swivelInertiaScale", 0.15, 0.0, 10.0);
            wheelLoadTorqueScale = b.comment("Torque resistance scale for Offroad Wheel Mounts under vehicle load.")
                    .defineInRange("wheelLoadTorqueScale", 1.0, 0.0, 10.0);
            enableAeronauticsReactionTorque = b.comment(
                    "If true, accelerating heavy flywheels imparts equal-and-opposite reaction torque to Sable SubLevels.")
                    .define("enableAeronauticsReactionTorque", false);
            b.pop();
        }
    }
}
