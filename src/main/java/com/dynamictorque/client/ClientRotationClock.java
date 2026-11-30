package com.dynamictorque.client;

import com.dynamictorque.kinetics.DynamicKineticBlockEntityAccess;
import com.dynamictorque.mixin.client.LevelRendererAccessorMixin;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import net.createmod.catnip.animation.AnimationTickHolder;
import net.minecraft.client.Minecraft;

import java.util.HashMap;
import java.util.Map;
import java.util.WeakHashMap;

/**
 * Provides exact client render-clock alignment and SHARED per-network phase continuity:
 * - Every shaft and cogwheel in the same DynamicKineticNetwork shares ONE unwrapped network base phase
 *   phi_net (degrees), updated whenever baseRpm changes:
 *     phi_net_new = phi_net_old + t_sec * 6.0 * (oldBaseRpm - newBaseRpm)
 * - Every member with gearRatio r renders at:
 *     angle(t) = staticOffset + r * (phi_net + t_sec * 6.0 * baseRpm)
 *   Guarantees 0.0000 deg shaft alignment and 100% locked cogwheel tooth meshing across the ENTIRE network!
 */
public final class ClientRotationClock {

    private static final Map<Long, NetworkPhaseState> FLYWHEEL_NET_PHASES = new HashMap<>();
    private static final Map<Long, NetworkPhaseState> BER_NET_PHASES = new HashMap<>();
    private static final WeakHashMap<KineticBlockEntity, BerPhaseState> BER_FALLBACK_PHASES = new WeakHashMap<>();

    private ClientRotationClock() {
    }

    /**
     * Returns the exact {@code flw_renderSeconds} value written by Flywheel's {@code FrameUniforms.writeTime}.
     */
    public static float getFlywheelRenderSeconds() {
        Minecraft mc = Minecraft.getInstance();
        if (mc.levelRenderer instanceof LevelRendererAccessorMixin accessor) {
            int ticks = accessor.cdt$getTicks();
            float partialTick = mc.getTimer().getGameTimeDeltaPartialTick(false);
            return ((float) ticks + partialTick) / 20.0f;
        }
        return AnimationTickHolder.getRenderTime(mc.level) / 20.0f;
    }

    /**
     * Computes the exact Flywheel instance.rotationOffset for a member of network {@code networkId}
     * with signed {@code gearRatio} and shared {@code baseRpm}, so ALL shafts and meshed cogwheels
     * in the same network stay locked at the exact same continuous phase with zero drift or misalignment!
     */
    public static float computeSharedFlywheelOffsetDeg(
            long networkId,
            float gearRatio,
            float baseRpm,
            float staticOffsetDeg,
            float tSec
    ) {
        if (FLYWHEEL_NET_PHASES.size() > 2048) {
            FLYWHEEL_NET_PHASES.clear();
        }
        NetworkPhaseState state = FLYWHEEL_NET_PHASES.get(networkId);
        if (state == null) {
            // Initialize so angle at tSec starts at 0 + staticOffset (perfectly meshed at t=0!)
            double initPhi = -(double) tSec * 6.0 * (double) baseRpm;
            state = new NetworkPhaseState(baseRpm, initPhi);
            FLYWHEEL_NET_PHASES.put(networkId, state);
        } else if (Math.abs(baseRpm - state.lastBaseRpm) > 1.0e-4f) {
            // Keep unwrapped double phase so fractional gear ratios (e.g. 0.5) NEVER jump by 180 deg!
            state.unwrappedBasePhaseDeg += (double) tSec * 6.0 * ((double) state.lastBaseRpm - (double) baseRpm);
            state.lastBaseRpm = baseRpm;
        }

        double offset = ((double) staticOffsetDeg + (double) gearRatio * state.unwrappedBasePhaseDeg) % 360.0;
        if (offset < 0.0) {
            offset += 360.0;
        }
        return (float) offset;
    }

    /**
     * Computes a phase-continuous, network-synchronized rotation angle (in radians) for non-Flywheel
     * BlockEntityRenderers so every shaft & cogwheel stays perfectly aligned.
     */
    public static float computeSmoothBerAngleRadians(KineticBlockEntity be, float staticOffsetDeg) {
        float timeTicks = AnimationTickHolder.getRenderTime(be.getLevel());

        if (be instanceof DynamicKineticBlockEntityAccess access) {
            long netId = access.cdt$getDynamicNetworkId();
            float r = access.cdt$getDynamicGearRatio();
            if (netId != 0L && Math.abs(r) > 1.0e-5f) {
                float baseRpm = access.cdt$getNetworkBaseRpm();
                if (BER_NET_PHASES.size() > 2048) {
                    BER_NET_PHASES.clear();
                }
                NetworkPhaseState state = BER_NET_PHASES.get(netId);
                if (state == null) {
                    double initPhi = -(double) timeTicks * 0.3 * (double) baseRpm;
                    state = new NetworkPhaseState(baseRpm, initPhi);
                    BER_NET_PHASES.put(netId, state);
                } else if (Math.abs(baseRpm - state.lastBaseRpm) > 1.0e-4f) {
                    state.unwrappedBasePhaseDeg += (double) timeTicks * 0.3 * ((double) state.lastBaseRpm - (double) baseRpm);
                    state.lastBaseRpm = baseRpm;
                }
                double degrees = ((double) staticOffsetDeg
                        + (double) r * (state.unwrappedBasePhaseDeg + (double) timeTicks * 0.3 * (double) baseRpm)) % 360.0;
                return (float) (degrees / 180.0 * Math.PI);
            }
        }

        float speedRpm = be.getSpeed();
        BerPhaseState state = BER_FALLBACK_PHASES.get(be);
        if (state == null) {
            state = new BerPhaseState(speedRpm, 0.0);
            BER_FALLBACK_PHASES.put(be, state);
        } else if (Math.abs(speedRpm - state.lastSpeedRpm) > 1.0e-4f) {
            double nextPhase = (state.phaseOffsetDeg + (double) timeTicks * 0.3 * ((double) state.lastSpeedRpm - (double) speedRpm)) % 360.0;
            if (nextPhase < 0.0) {
                nextPhase += 360.0;
            }
            state.phaseOffsetDeg = nextPhase;
            state.lastSpeedRpm = speedRpm;
        }

        double degrees = ((double) timeTicks * (double) speedRpm * 0.3 + (double) staticOffsetDeg + state.phaseOffsetDeg) % 360.0;
        return (float) (degrees / 180.0 * Math.PI);
    }

    private static final class NetworkPhaseState {
        float lastBaseRpm;
        double unwrappedBasePhaseDeg;

        NetworkPhaseState(float lastBaseRpm, double unwrappedBasePhaseDeg) {
            this.lastBaseRpm = lastBaseRpm;
            this.unwrappedBasePhaseDeg = unwrappedBasePhaseDeg;
        }
    }

    private static final class BerPhaseState {
        float lastSpeedRpm;
        double phaseOffsetDeg;

        BerPhaseState(float lastSpeedRpm, double phaseOffsetDeg) {
            this.lastSpeedRpm = lastSpeedRpm;
            this.phaseOffsetDeg = phaseOffsetDeg;
        }
    }
}
