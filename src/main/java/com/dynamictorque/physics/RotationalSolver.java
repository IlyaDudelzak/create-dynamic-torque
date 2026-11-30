package com.dynamictorque.physics;

import java.util.ArrayList;
import java.util.List;

/**
 * Pure-Java physics snapshot & semi-implicit rotational solver for one or more kinetic networks
 * coupled by optional slipping Fluid Clutches.
 */
public final class RotationalSolver {

    public record GeneratorSpec(
            double nominalRpmAbs,
            double nominalTorquePNm,
            double gearRatio,
            int naturalDirectionSign,
            boolean creativeMotor,
            double creativeTargetRpm
    ) {
    }

    public record ConsumerSpec(
            double baseTorquePNm,
            double loadFactor,
            double gearRatio
    ) {
        public double effectiveLocalTorque() {
            return Math.max(0.0, baseTorquePNm * loadFactor);
        }
    }

    public record ExternalLoadSpec(
            double externalTorquePNm,
            double extraInertiaKpgM2,
            double viscousDampingPNmPerRadSec,
            double gearRatio
    ) {
    }

    /**
     * Conservative bidirectional two-body angular coupling between a kinetic network member (Body 1)
     * at gearRatio and an external physical rigid body (Body 2, e.g. a Sable SubLevel on a SwivelBearing).
     *
     * Applies exact equal-and-opposite angular impulse (+J to Body 1, -J to Body 2):
     * - Only damps RELATIVE velocity (omega_2 - omega_1), never common-mode rotation!
     * - When omega_1 == omega_2 and theta_1 == theta_2, J == 0 (ZERO energy drained when coasting!).
     * - Tracks Body 2's predicted angular velocity across substeps and outputs {@link #appliedImpulseToNetPNmS}
     *   so the caller applies the EXACT equal-and-opposite impulse (-appliedImpulseToNetPNmS) to Body 2!
     */
    public static final class AngularCouplingSpec {
        public final double initialAngleErrorRad;
        public final double initialBodyOmegaRad;
        public final double bodyInertiaNetKpgM2;
        public final double naturalFreqRadSec;
        public final double dampingRatio;
        public final double maxTorquePNm;
        public final double gearRatio;

        /** Working substep state for Body 2 prediction across substeps. */
        double simBodyOmegaRad;
        double simBodyAngleOffsetRad;

        /**
         * Output: exact signed angular impulse (pN*m*s) applied into the kinetic network at the member shaft
         * over the full tick. Apply the EXACT opposite (-appliedImpulseToNetPNmS / scale) to Body 2!
         */
        public double appliedImpulseToNetPNmS;

        public AngularCouplingSpec(
                double initialAngleErrorRad,
                double initialBodyOmegaRad,
                double bodyInertiaNetKpgM2,
                double naturalFreqRadSec,
                double dampingRatio,
                double maxTorquePNm,
                double gearRatio
        ) {
            this.initialAngleErrorRad = initialAngleErrorRad;
            this.initialBodyOmegaRad = initialBodyOmegaRad;
            this.bodyInertiaNetKpgM2 = Math.max(0.5, bodyInertiaNetKpgM2);
            this.naturalFreqRadSec = Math.max(0.5, naturalFreqRadSec);
            this.dampingRatio = Math.max(0.1, dampingRatio);
            this.maxTorquePNm = Math.max(0.0, maxTorquePNm);
            this.gearRatio = gearRatio;
            this.simBodyOmegaRad = initialBodyOmegaRad;
            this.simBodyAngleOffsetRad = 0.0;
            this.appliedImpulseToNetPNmS = 0.0;
        }
    }

    public static final class NetworkState {
        public final long id;
        /** Continuous unwrapped angular position (phase theta) of the network anchor shaft in degrees. */
        public double baseAngleDeg;
        /** Angular displacement integrated during the most recent tick (degrees). */
        public double baseAngleDeltaDegThisTick;
        public double baseRpm;
        public double baseAccelRpmPerSec;
        public double effectiveInertiaKpgM2;
        public double totalGeneratorTorqueRefPNm;
        public double totalConsumerTorqueRefPNm;
        public double netTorqueRefPNm;
        public boolean stalled;
        public final List<GeneratorSpec> generators = new ArrayList<>();
        public final List<ConsumerSpec> consumers = new ArrayList<>();
        public final List<ExternalLoadSpec> externalLoads = new ArrayList<>();
        public final List<AngularCouplingSpec> angularCouplings = new ArrayList<>();
        public double bearingFrictionRefPNm;
        public double maxAbsGearRatio = 1.0;

        public NetworkState(long id, double baseRpm, double effectiveInertiaKpgM2) {
            this.id = id;
            this.baseRpm = baseRpm;
            this.effectiveInertiaKpgM2 = effectiveInertiaKpgM2;
        }
    }

    public static final class ClutchLink {
        public final NetworkState sideA;
        public final double ratioA;
        public final NetworkState sideB;
        public final double ratioB;
        /** Normalized engagement in [0.0, 1.0]. 0 = disengaged, 1 = full analog slip limit. */
        public final double engagement;
        public final double maxClutchTorquePNm;
        /** Viscous stiffness (pN*m per rad/s of slip) at engagement = 1.0. */
        public final double viscousGainPNmPerRadSec;
        /** Output diagnostic: last transferred torque from A to B (signed, pN*m). */
        public double lastTransferredTorquePNm;
        /** Output diagnostic: slip speed (omegaA - omegaB) in RPM. */
        public double lastSlipRpm;

        public ClutchLink(
                NetworkState sideA,
                double ratioA,
                NetworkState sideB,
                double ratioB,
                double engagement,
                double maxClutchTorquePNm,
                double viscousGainPNmPerRadSec
        ) {
            this.sideA = sideA;
            this.ratioA = ratioA;
            this.sideB = sideB;
            this.ratioB = ratioB;
            this.engagement = Math.max(0.0, Math.min(1.0, engagement));
            this.maxClutchTorquePNm = Math.max(0.0, maxClutchTorquePNm);
            this.viscousGainPNmPerRadSec = Math.max(0.0, viscousGainPNmPerRadSec);
        }
    }

    public record SolverConfig(
            int substeps,
            double minNetworkInertiaKpgM2,
            double stopThresholdRpm,
            double maxNetworkRpm,
            double aeroDragCoefficient,
            double gearStepEfficiency
    ) {
        public static SolverConfig defaults() {
            return new SolverConfig(
                    4,
                    0.5,
                    0.05,
                    256.0,
                    0.002,
                    0.985
            );
        }
    }

    private RotationalSolver() {
    }

    /**
     * Advances a coupled group of networks by dtSeconds (typically 0.05s = 1 Minecraft tick)
     * using unconditionally stable semi-implicit Euler substeps with Coulomb stiction and
     * reduced-inertia bounded clutch coupling.
     */
    public static void stepCoupled(
            List<NetworkState> networks,
            List<ClutchLink> clutches,
            GeneratorTorqueCurve curve,
            SolverConfig config,
            double dtSeconds
    ) {
        if (networks.isEmpty() || dtSeconds <= 0.0) {
            return;
        }
        int steps = Math.max(1, config.substeps());
        double subDt = dtSeconds / steps;
        double[] initialRpms = new double[networks.size()];
        double[] accumulatedAngleDeltaDeg = new double[networks.size()];
        for (int i = 0; i < networks.size(); i++) {
            NetworkState net = networks.get(i);
            initialRpms[i] = net.baseRpm;
            accumulatedAngleDeltaDeg[i] = 0.0;
            for (AngularCouplingSpec ac : net.angularCouplings) {
                ac.simBodyOmegaRad = ac.initialBodyOmegaRad;
                ac.simBodyAngleOffsetRad = 0.0;
                ac.appliedImpulseToNetPNmS = 0.0;
            }
        }

        double[] clutchTorqueRef = new double[networks.size()];

        for (int step = 0; step < steps; step++) {
            for (int i = 0; i < networks.size(); i++) {
                clutchTorqueRef[i] = 0.0;
            }

            // 1. Compute analog Clutch slip coupling torques between networks
            for (ClutchLink link : clutches) {
                if (link.engagement <= 1.0e-6 || link.sideA == link.sideB) {
                    link.lastTransferredTorquePNm = 0.0;
                    link.lastSlipRpm = 0.0;
                    continue;
                }
                double rpmA = link.sideA.baseRpm * link.ratioA;
                double rpmB = link.sideB.baseRpm * link.ratioB;
                double slipRpm = rpmA - rpmB;
                link.lastSlipRpm = slipRpm;
                double slipRad = RotationalUnits.rpmToRadPerSec(slipRpm);

                // Progressive quadratic torque capacity (e^2): gives fine delicate slip at 1/15 (~36 pN*m)
                // for small water wheels while scaling up to ~7136 pN*m at 14/15 for high-level steam engines!
                double maxTorque = link.maxClutchTorquePNm * link.engagement * link.engagement;
                double viscousTorque = link.viscousGainPNmPerRadSec * link.engagement * slipRad;

                // Bound by exact single-substep synchronization torque to prevent overshoot/oscillation
                double iEffA = effectiveInertiaTotal(link.sideA, config);
                double iEffB = effectiveInertiaTotal(link.sideB, config);
                double iAtClutchA = iEffA / Math.max(1.0e-6, link.ratioA * link.ratioA);
                double iAtClutchB = iEffB / Math.max(1.0e-6, link.ratioB * link.ratioB);
                double iReduced = (iAtClutchA * iAtClutchB) / Math.max(1.0e-9, iAtClutchA + iAtClutchB);
                double syncTorque = (iReduced * Math.abs(slipRad)) / subDt;

                double clampedMag = Math.min(Math.min(Math.abs(viscousTorque), maxTorque), syncTorque);
                double torqueAtoB = Math.copySign(clampedMag, slipRad);
                link.lastTransferredTorquePNm = torqueAtoB;

                int idxA = networks.indexOf(link.sideA);
                int idxB = networks.indexOf(link.sideB);
                if (idxA >= 0) {
                    // Side A loses torqueAtoB reflected by ratioA
                    clutchTorqueRef[idxA] -= torqueAtoB * link.ratioA;
                }
                if (idxB >= 0) {
                    // Side B gains torqueAtoB reflected by ratioB
                    clutchTorqueRef[idxB] += torqueAtoB * link.ratioB;
                }
            }

            // 2. Advance each network's angular velocity AND symplectic angular position (theta, omega)
            for (int i = 0; i < networks.size(); i++) {
                NetworkState net = networks.get(i);
                stepSingleNetworkSubstep(net, clutchTorqueRef[i], accumulatedAngleDeltaDeg[i], curve, config, subDt);
                double dThetaDeg = net.baseRpm * 6.0 * subDt;
                net.baseAngleDeg += dThetaDeg;
                accumulatedAngleDeltaDeg[i] += dThetaDeg;
            }
        }

        // Compute average angular acceleration & total angular displacement over the full tick
        for (int i = 0; i < networks.size(); i++) {
            NetworkState net = networks.get(i);
            net.baseAccelRpmPerSec = (net.baseRpm - initialRpms[i]) / dtSeconds;
            net.baseAngleDeltaDegThisTick = accumulatedAngleDeltaDeg[i];
        }
    }

    private static double effectiveInertiaTotal(NetworkState net, SolverConfig config) {
        double extra = 0.0;
        for (ExternalLoadSpec ext : net.externalLoads) {
            extra += Math.max(0.0, ext.extraInertiaKpgM2()) * ext.gearRatio() * ext.gearRatio();
        }
        return Math.max(config.minNetworkInertiaKpgM2(), net.effectiveInertiaKpgM2 + extra);
    }

    static void stepSingleNetworkSubstep(
            NetworkState net,
            double clutchTorqueRefPNm,
            double accumulatedAngleDeltaDeg,
            GeneratorTorqueCurve curve,
            SolverConfig config,
            double subDt
    ) {
        double iEff = effectiveInertiaTotal(net, config);
        double omegaRad = RotationalUnits.rpmToRadPerSec(net.baseRpm);

        // Check for Creative Motor stiff governor (still computes exact reaction impulse for coupled bearings!)
        for (GeneratorSpec gen : net.generators) {
            if (gen.creativeMotor() && Math.abs(gen.gearRatio()) > 1.0e-6) {
                double targetBaseRpm = (gen.creativeTargetRpm() * gen.naturalDirectionSign()) / gen.gearRatio();
                double clampedTarget = clampBaseRpm(targetBaseRpm, net.maxAbsGearRatio, config.maxNetworkRpm());
                double diff = clampedTarget - net.baseRpm;
                double maxDelta = Math.max(32.0, Math.abs(diff)) * subDt * 20.0;
                if (Math.abs(diff) <= maxDelta) {
                    net.baseRpm = clampedTarget;
                } else {
                    net.baseRpm += Math.copySign(maxDelta, diff);
                }
                double creativeOmegaRad = RotationalUnits.rpmToRadPerSec(net.baseRpm);
                for (AngularCouplingSpec ac : net.angularCouplings) {
                    double r = ac.gearRatio;
                    if (Math.abs(r) < 1.0e-6) continue;
                    // Creative Motor has infinite inertia -> reduced inertia == bodyInertia!
                    double iRed = ac.bodyInertiaNetKpgM2;
                    double k = iRed * ac.naturalFreqRadSec * ac.naturalFreqRadSec;
                    double c = 2.0 * ac.dampingRatio * iRed * ac.naturalFreqRadSec;
                    double liveErrorRad = ac.initialAngleErrorRad + ac.simBodyAngleOffsetRad
                            - Math.toRadians(accumulatedAngleDeltaDeg * r);
                    double relOmega = ac.simBodyOmegaRad - creativeOmegaRad * r;
                    double rawTorque = k * liveErrorRad + c * relOmega;
                    double implicitFactor = 1.0 / (1.0 + (c * subDt + k * subDt * subDt) / iRed);
                    double effTorque = ac.maxTorquePNm > 0.0
                            ? Math.max(-ac.maxTorquePNm, Math.min(ac.maxTorquePNm, rawTorque * implicitFactor))
                            : rawTorque * implicitFactor;
                    double subImpulse = effTorque * subDt;
                    ac.appliedImpulseToNetPNmS += subImpulse;
                    ac.simBodyOmegaRad -= subImpulse / ac.bodyInertiaNetKpgM2;
                    ac.simBodyAngleOffsetRad += ac.simBodyOmegaRad * subDt;
                }
                net.totalGeneratorTorqueRefPNm = 0.0;
                net.totalConsumerTorqueRefPNm = 0.0;
                net.netTorqueRefPNm = 0.0;
                net.stalled = false;
                return;
            }
        }

        // Accumulate generator torques & damping slopes
        double genTorqueRef = 0.0;
        double dampingSlope = 0.0;
        for (GeneratorSpec gen : net.generators) {
            double r = gen.gearRatio();
            int dir = gen.naturalDirectionSign();
            if (dir == 0 || Math.abs(r) < 1.0e-6) {
                continue;
            }
            double alignedLocalRpm = net.baseRpm * r * dir;
            double localTorque = curve.computeTorque(gen.nominalTorquePNm(), gen.nominalRpmAbs(), alignedLocalRpm);
            double localSlope = curve.computeDampingSlopeRad(gen.nominalTorquePNm(), gen.nominalRpmAbs(), alignedLocalRpm);
            genTorqueRef += r * dir * localTorque;
            dampingSlope += r * r * localSlope;
        }

        // Accumulate dissipative consumer torques + bearing friction
        double resistTorqueRef = Math.max(0.0, net.bearingFrictionRefPNm);
        for (ConsumerSpec cons : net.consumers) {
            resistTorqueRef += Math.abs(cons.gearRatio()) * cons.effectiveLocalTorque();
        }

        // Accumulate external loads (e.g., propellers, wheels, torsion springs)
        double externalDirectionalTorqueRef = 0.0;
        for (ExternalLoadSpec ext : net.externalLoads) {
            double r = ext.gearRatio();
            externalDirectionalTorqueRef += r * ext.externalTorquePNm();
            dampingSlope += r * r * Math.max(0.0, ext.viscousDampingPNmPerRadSec());
        }

        // Accumulate conservative two-body angular couplings (SwivelBearing physical contraptions!).
        // Computes the EXACT equal-and-opposite impulse J using two-body reduced inertia I_red = (I1 * I2) / (I1 + I2):
        // Body 1 (kinetic network) receives +J; Body 2 (Sable rigid body) receives -J!
        for (AngularCouplingSpec ac : net.angularCouplings) {
            double r = ac.gearRatio;
            if (Math.abs(r) < 1.0e-6) continue;
            double i1AtShaft = iEff / (r * r);
            double i2AtShaft = ac.bodyInertiaNetKpgM2;
            double iRed = (i1AtShaft * i2AtShaft) / Math.max(1.0e-9, i1AtShaft + i2AtShaft);

            double k = iRed * ac.naturalFreqRadSec * ac.naturalFreqRadSec;
            double c = 2.0 * ac.dampingRatio * iRed * ac.naturalFreqRadSec;

            double localOmegaRad = omegaRad * r;
            double liveErrorRad = ac.initialAngleErrorRad + ac.simBodyAngleOffsetRad
                    - Math.toRadians(accumulatedAngleDeltaDeg * r);
            double relOmega = ac.simBodyOmegaRad - localOmegaRad;

            // Exact two-body implicit spring-damper factor: critically damped, NEVER overshoots,
            // and vanishes identically when relOmega == 0 and liveErrorRad == 0 (zero energy drain!)
            double rawTorque = k * liveErrorRad + c * relOmega;
            double implicitFactor = 1.0 / (1.0 + (c * subDt + k * subDt * subDt) / Math.max(1.0e-6, iRed));
            double effTorque = rawTorque * implicitFactor;
            if (ac.maxTorquePNm > 0.0) {
                effTorque = Math.max(-ac.maxTorquePNm, Math.min(ac.maxTorquePNm, effTorque));
            }

            // Apply +effTorque directly to Body 1 (do NOT add artificial dampingSlope here because
            // implicitFactor already stabilized the exact impulse — so +J applied to Body 1 equals -J applied to Body 2!)
            externalDirectionalTorqueRef += r * effTorque;

            double subImpulse = effTorque * subDt;
            ac.appliedImpulseToNetPNmS += subImpulse;
            ac.simBodyOmegaRad -= subImpulse / i2AtShaft;
            ac.simBodyAngleOffsetRad += ac.simBodyOmegaRad * subDt;
        }

        // Quadratic aerodynamic drag (prevents runaway overspeed naturally)
        double aeroDrag = config.aeroDragCoefficient() * omegaRad * Math.abs(omegaRad);
        double aeroSlope = 2.0 * config.aeroDragCoefficient() * Math.abs(omegaRad);
        dampingSlope += aeroSlope;

        double driveTorqueRef = genTorqueRef + clutchTorqueRefPNm + externalDirectionalTorqueRef;

        net.totalGeneratorTorqueRefPNm = genTorqueRef;
        net.totalConsumerTorqueRefPNm = resistTorqueRef;

        // Coulomb stiction check at near-zero speed: resistive loads can hold the network stopped,
        // but can never accelerate a stopped network backwards.
        if (Math.abs(net.baseRpm) <= config.stopThresholdRpm()) {
            if (Math.abs(driveTorqueRef) <= resistTorqueRef) {
                net.baseRpm = 0.0;
                net.netTorqueRefPNm = 0.0;
                net.stalled = Math.abs(driveTorqueRef) > 1.0e-4 && resistTorqueRef > 1.0e-4;
                return;
            }
            // Break away from rest in the direction of driveTorqueRef
            double netTorque = driveTorqueRef - Math.copySign(resistTorqueRef, driveTorqueRef);
            double denom = iEff + dampingSlope * subDt;
            double deltaOmega = (netTorque * subDt) / denom;
            double newRpm = RotationalUnits.radPerSecToRpm(omegaRad + deltaOmega);
            net.baseRpm = clampBaseRpm(newRpm, net.maxAbsGearRatio, config.maxNetworkRpm());
            net.netTorqueRefPNm = netTorque;
            net.stalled = false;
            return;
        }

        // Moving state: resistive torque opposes current direction of motion
        double motionSign = Math.signum(omegaRad);
        double netTorque = driveTorqueRef - motionSign * resistTorqueRef - aeroDrag;
        double denom = iEff + dampingSlope * subDt;
        double deltaOmega = (netTorque * subDt) / denom;
        double nextOmega = omegaRad + deltaOmega;

        // Zero-crossing clamp: if friction/consumers caused omega to cross zero and drive doesn't
        // overpower static friction in the new direction, clamp cleanly to rest.
        if (omegaRad * nextOmega <= 0.0 && Math.abs(driveTorqueRef) <= resistTorqueRef) {
            net.baseRpm = 0.0;
            net.netTorqueRefPNm = 0.0;
            net.stalled = Math.abs(driveTorqueRef) > 1.0e-4;
            return;
        }

        double nextRpm = RotationalUnits.radPerSecToRpm(nextOmega);
        if (Math.abs(nextRpm) < config.stopThresholdRpm() && Math.abs(driveTorqueRef) <= resistTorqueRef) {
            nextRpm = 0.0;
        }
        net.baseRpm = clampBaseRpm(nextRpm, net.maxAbsGearRatio, config.maxNetworkRpm());
        net.netTorqueRefPNm = netTorque;
        net.stalled = false;
    }

    private static double clampBaseRpm(double baseRpm, double maxAbsGearRatio, double maxNetworkRpm) {
        double maxRatio = Math.max(1.0, maxAbsGearRatio);
        double maxBase = maxNetworkRpm / maxRatio;
        if (baseRpm > maxBase) {
            return maxBase;
        }
        if (baseRpm < -maxBase) {
            return -maxBase;
        }
        return baseRpm;
    }

    /**
     * Conservation of angular momentum when merging two kinetic networks rigidly:
     * omega_merged = (I_1 * omega_1 + I_2 * omega_2) / (I_1 + I_2).
     * Both speeds and inertias must already be expressed at the common reference shaft.
     */
    public static double computeMergedRpm(double inertia1, double rpm1, double inertia2, double rpm2) {
        double i1 = Math.max(0.0, inertia1);
        double i2 = Math.max(0.0, inertia2);
        double totalI = i1 + i2;
        if (totalI <= 1.0e-9) {
            return 0.0;
        }
        return (i1 * rpm1 + i2 * rpm2) / totalI;
    }

    /**
     * Energy-conserving speed equalization when connecting two networks rotating in the same direction
     * (or connecting a stopped branch to a running network):
     *   0.5 * (I_1 + I_2) * omega_merged^2 = 0.5 * I_1 * omega_1^2 + 0.5 * I_2 * omega_2^2
     *   => omega_merged = sign * sqrt((I_1 * omega_1^2 + I_2 * omega_2^2) / (I_1 + I_2)).
     * Falls back to momentum conservation if speeds have opposite signs.
     */
    public static double computeEnergyConservingMergedRpm(double inertia1, double rpm1, double inertia2, double rpm2) {
        double i1 = Math.max(0.0, inertia1);
        double i2 = Math.max(0.0, inertia2);
        double totalI = i1 + i2;
        if (totalI <= 1.0e-9) {
            return 0.0;
        }
        if (rpm1 * rpm2 < -1.0e-9) {
            return computeMergedRpm(i1, rpm1, i2, rpm2);
        }
        double sign;
        if (Math.abs(rpm1) > 1.0e-6) {
            sign = Math.signum(rpm1);
        } else if (Math.abs(rpm2) > 1.0e-6) {
            sign = Math.signum(rpm2);
        } else {
            return 0.0;
        }
        double energyNum = i1 * rpm1 * rpm1 + i2 * rpm2 * rpm2;
        return sign * Math.sqrt(Math.max(0.0, energyNum / totalI));
    }

    /**
     * Asymmetric CVT gear ratio calculation for Create's Rotation Speed Controller.
     * - Allows large speed reduction (e.g. 256 RPM -> 1 RPM, down to minUnderdriveRatio = 1/256).
     * - Caps speed overdrive (e.g. maxOverdriveRatio = 4.0, so 1 RPM cannot become 256 RPM).
     * - Safely handles near-zero input speed without division by zero.
     *
     * @return signed ratio r such that outputRpm = inputRpm * r
     */
    public static double computeAsymmetricCvtRatio(
            double inputRpm,
            double targetOutputRpm,
            double minUnderdriveRatio,
            double maxOverdriveRatio
    ) {
        if (Math.abs(targetOutputRpm) < 1.0e-4) {
            return 0.0;
        }
        double minR = Math.max(1.0 / 256.0, Math.min(1.0, minUnderdriveRatio));
        double maxR = Math.max(1.0, maxOverdriveRatio);

        if (Math.abs(inputRpm) < 0.25) {
            // Near cold start, smoothly stay at max allowed overdrive ratio without sign-flip jitter
            return Math.copySign(maxR, targetOutputRpm);
        }

        double desired = targetOutputRpm / inputRpm;
        double mag = Math.abs(desired);
        double clampedMag = Math.max(minR, Math.min(maxR, mag));
        return Math.copySign(clampedMag, desired);
    }

    /**
     * Pure-Java analog redstone mapping for the Fluid Clutch:
     * - Normal (inverted = false):   0 -> 0 (off), 1..14 -> slip, 15 -> 15 (rigid shaft)
     * - Inverted (inverted = true): 15 -> 0 (off), 1..14 -> slip,  0 -> 15 (rigid shaft)
     */
    public static int mapAnalogClutchSignal(int rawRedstoneSignal, boolean inverted) {
        int clamped = Math.max(0, Math.min(15, rawRedstoneSignal));
        return inverted ? (15 - clamped) : clamped;
    }
}
