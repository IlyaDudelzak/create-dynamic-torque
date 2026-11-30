package com.dynamictorque.mixin;

import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import com.simibubi.create.content.kinetics.gauge.StressGaugeBlockEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/**
 * Prevents StressGaugeBlockEntity.onSpeedChanged() from throwing a NullPointerException
 * when attached to a generator-less inertia/coasting network where getOrCreateNetwork() is null.
 */
@Mixin(value = StressGaugeBlockEntity.class, remap = false)
public abstract class StressGaugeBlockEntityMixin {

    @Inject(
            method = "onSpeedChanged",
            at = @At(
                    value = "INVOKE",
                    target = "Lcom/simibubi/create/content/kinetics/gauge/StressGaugeBlockEntity;getOrCreateNetwork()Lcom/simibubi/create/content/kinetics/KineticNetwork;"
            ),
            cancellable = true
    )
    private void cdt$guardNullNetworkOnSpeedChanged(float prevSpeed, CallbackInfo ci) {
        KineticBlockEntity self = (KineticBlockEntity) (Object) this;
        if (!self.hasNetwork() || self.getOrCreateNetwork() == null) {
            self.setChanged();
            ci.cancel();
        }
    }
}
