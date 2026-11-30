package com.dynamictorque.mixin.client;

import com.dynamictorque.client.ClientRotationClock;
import com.dynamictorque.config.DynamicTorqueConfig;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import com.simibubi.create.content.kinetics.base.RotatingInstance;
import net.minecraft.core.Direction;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Shadow;
import org.spongepowered.asm.mixin.Unique;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

/**
 * Eliminates visual angle-snapping / flickering on all Flywheel RotatingInstances (Create shafts,
 * cogwheels, water wheels, flywheels, presses, and Create: Aeronautics bearings) when speed changes.
 *
 * Flywheel's rotating.vert computes:
 *   degrees = instance.offset + flw_renderSeconds * instance.speed
 * Whenever instance.speed changes from s_old to s_new at render clock t_sec, we shift instance.offset by:
 *   offset_new = (offset_old + staticDelta + t_sec * (s_old - s_new)) mod 360
 * so the rendered angle is 100% continuous with zero visual jump or blink!
 */
@Mixin(value = RotatingInstance.class, remap = false)
public abstract class RotatingInstanceMixin {

    @Shadow
    public byte rotationAxisX;

    @Shadow
    public byte rotationAxisY;

    @Shadow
    public byte rotationAxisZ;

    @Shadow
    public float rotationalSpeed;

    @Shadow
    public float rotationOffset;

    @Unique
    private boolean cdt$initialized = false;

    @Unique
    private boolean cdt$inSetup = false;

    @Unique
    private float cdt$prevSpeed = 0.0f;

    @Unique
    private float cdt$prevOffset = 0.0f;

    @Unique
    private float cdt$lastStaticOffset = 0.0f;

    @Unique
    private byte cdt$prevAxisX = 0;

    @Unique
    private byte cdt$prevAxisY = 0;

    @Unique
    private byte cdt$prevAxisZ = 0;

    @Inject(
            method = "setup(Lcom/simibubi/create/content/kinetics/base/KineticBlockEntity;Lnet/minecraft/core/Direction$Axis;F)Lcom/simibubi/create/content/kinetics/base/RotatingInstance;",
            at = @At("HEAD")
    )
    private void cdt$captureStateBeforeSetup(
            KineticBlockEntity blockEntity,
            Direction.Axis axis,
            float speed,
            CallbackInfoReturnable<RotatingInstance> cir
    ) {
        cdt$inSetup = true;
        cdt$prevSpeed = this.rotationalSpeed;
        cdt$prevOffset = this.rotationOffset;
        cdt$prevAxisX = this.rotationAxisX;
        cdt$prevAxisY = this.rotationAxisY;
        cdt$prevAxisZ = this.rotationAxisZ;
    }

    @Inject(
            method = "setup(Lcom/simibubi/create/content/kinetics/base/KineticBlockEntity;Lnet/minecraft/core/Direction$Axis;F)Lcom/simibubi/create/content/kinetics/base/RotatingInstance;",
            at = @At("RETURN")
    )
    private void cdt$preservePhaseAfterSetup(
            KineticBlockEntity blockEntity,
            Direction.Axis axis,
            float speed,
            CallbackInfoReturnable<RotatingInstance> cir
    ) {
        cdt$inSetup = false;
        if (!DynamicTorqueConfig.isSmoothRotationFixEnabled()) {
            cdt$initialized = false;
            return;
        }

        float newStaticOffset = this.rotationOffset;
        boolean sameAxis = cdt$initialized
                && cdt$prevAxisX == this.rotationAxisX
                && cdt$prevAxisY == this.rotationAxisY
                && cdt$prevAxisZ == this.rotationAxisZ;
        float tSec = ClientRotationClock.getFlywheelRenderSeconds();

        // Preferred path: SHARED network phase!
        // Every shaft & cogwheel in the same DynamicKineticNetwork derives its rotationOffset from ONE
        // shared unwrapped network phase phi_net * gearRatio + staticOffset -> 0.0000 deg misalignment!
        if (blockEntity instanceof com.dynamictorque.kinetics.DynamicKineticBlockEntityAccess access) {
            long netId = access.cdt$getDynamicNetworkId();
            float r = access.cdt$getDynamicGearRatio();
            if (netId != 0L && Math.abs(r) > 1.0e-5f) {
                float baseRpm = access.cdt$getNetworkBaseRpm();
                // Make sure rotationalSpeed matches exact baseRpm * r * 6.0f (consistent with shared phase!)
                // Only override when setup() used blockEntity's own speed (standard shafts/cogs/wheels)
                if (Math.abs(speed - blockEntity.getSpeed()) < 0.05f) {
                    this.rotationalSpeed = baseRpm * r * 6.0f;
                    this.rotationOffset = ClientRotationClock.computeSharedFlywheelOffsetDeg(
                            netId, r, baseRpm, newStaticOffset, tSec
                    );
                    cdt$initialized = true;
                    cdt$lastStaticOffset = newStaticOffset;
                    return;
                }
            }
        }

        if (!sameAxis) {
            cdt$initialized = true;
            cdt$lastStaticOffset = newStaticOffset;
            return;
        }

        // Fallback for non-networked or custom-speed instances: preserve exact per-instance continuous phase
        float staticDelta = newStaticOffset - cdt$lastStaticOffset;
        double currentRenderedDeg = (double) cdt$prevOffset + (double) staticDelta + (double) tSec * (double) cdt$prevSpeed;
        double continuous = (currentRenderedDeg - (double) tSec * (double) this.rotationalSpeed) % 360.0;
        if (continuous < 0.0) {
            continuous += 360.0;
        }
        this.rotationOffset = (float) continuous;
        cdt$lastStaticOffset = newStaticOffset;
    }

    @Inject(method = "setRotationalSpeed", at = @At("HEAD"))
    private void cdt$preservePhaseOnDirectSpeedSet(float newSpeedDegPerSec, CallbackInfoReturnable<RotatingInstance> cir) {
        if (cdt$inSetup || !DynamicTorqueConfig.isSmoothRotationFixEnabled()) {
            return;
        }
        if (!cdt$initialized) {
            cdt$initialized = true;
            cdt$lastStaticOffset = this.rotationOffset;
            return;
        }
        float oldSpeedDegPerSec = this.rotationalSpeed;
        if (Math.abs(oldSpeedDegPerSec - newSpeedDegPerSec) > 1.0e-4f) {
            float tSec = ClientRotationClock.getFlywheelRenderSeconds();
            double continuous = ((double) this.rotationOffset
                    + (double) tSec * ((double) oldSpeedDegPerSec - (double) newSpeedDegPerSec)) % 360.0;
            if (continuous < 0.0) {
                continuous += 360.0;
            }
            this.rotationOffset = (float) continuous;
        }
    }
}
