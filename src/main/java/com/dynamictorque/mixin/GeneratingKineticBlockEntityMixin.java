package com.dynamictorque.mixin;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.DynamicKineticBlockEntityAccess;
import com.simibubi.create.content.kinetics.base.GeneratingKineticBlockEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/**
 * Prevents idle GeneratingKineticBlockEntities (such as unwatered Water Wheels acting as flywheels
 * in an inertia/coasting or clutch-driven network) from calling detachKinetics() + setSpeed(0)
 * during lazyTick() -> determineAndApplyFlowScore() -> updateGeneratedRotation() -> applyNewSpeed(speed, 0).
 */
@Mixin(value = GeneratingKineticBlockEntity.class, remap = false)
public abstract class GeneratingKineticBlockEntityMixin {

    @Inject(method = "applyNewSpeed", at = @At("HEAD"), cancellable = true)
    private void cdt$preventZeroSpeedDetachInDynamicNetwork(float prevSpeed, float speed, CallbackInfo ci) {
        if (!DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        if (speed == 0.0f && this instanceof DynamicKineticBlockEntityAccess access) {
            if (access.cdt$getDynamicNetworkId() != 0L) {
                ci.cancel();
            }
        }
    }
}
