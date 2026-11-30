package com.dynamictorque.mixin;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.DynamicNetworkManager;
import com.simibubi.create.content.kinetics.KineticNetwork;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import net.minecraft.world.level.Level;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Shadow;
import org.spongepowered.asm.mixin.Unique;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

import java.util.Map;

@Mixin(value = KineticNetwork.class, remap = false)
public abstract class KineticNetworkMixin {

    @Shadow
    public Map<KineticBlockEntity, Float> members;

    @Unique
    private Level cdt$resolveLevel() {
        for (KineticBlockEntity be : members.keySet()) {
            if (be != null && be.getLevel() != null) {
                return be.getLevel();
            }
        }
        return null;
    }

    @Inject(method = "add", at = @At("TAIL"))
    private void cdt$onAdd(KineticBlockEntity be, CallbackInfo ci) {
        if (be != null && be.getLevel() != null && !be.getLevel().isClientSide) {
            DynamicNetworkManager.onCreateNetworkChanged(be.getLevel(), (KineticNetwork) (Object) this);
        }
    }

    @Inject(method = "addSilently", at = @At("TAIL"))
    private void cdt$onAddSilently(KineticBlockEntity be, float lastCapacity, float lastStress, CallbackInfo ci) {
        if (be != null && be.getLevel() != null && !be.getLevel().isClientSide) {
            DynamicNetworkManager.onCreateNetworkChanged(be.getLevel(), (KineticNetwork) (Object) this);
        }
    }

    @Inject(method = "remove", at = @At("TAIL"))
    private void cdt$onRemove(KineticBlockEntity be, CallbackInfo ci) {
        Level level = be != null ? be.getLevel() : cdt$resolveLevel();
        if (level != null && !level.isClientSide) {
            DynamicNetworkManager.onCreateNetworkChanged(level, (KineticNetwork) (Object) this);
        }
    }

    @Inject(method = "updateNetwork", at = @At("TAIL"))
    private void cdt$onUpdateNetwork(CallbackInfo ci) {
        Level level = cdt$resolveLevel();
        if (level != null && !level.isClientSide) {
            DynamicNetworkManager.onCreateNetworkChanged(level, (KineticNetwork) (Object) this);
        }
    }

    /**
     * Prevent Create's vanilla network sync from marking members overstressed when Dynamic Torque handles load.
     */
    @Inject(method = "calculateStress", at = @At("HEAD"), cancellable = true)
    private void cdt$suppressVanillaOverstress(CallbackInfoReturnable<Float> cir) {
        if (DynamicTorqueConfig.SERVER.enabled.get()) {
            cir.setReturnValue(0.0f);
        }
    }
}
