package com.dynamictorque.mixin;

import com.dynamictorque.client.GogglesTooltipHandler;
import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.DynamicKineticBlockEntityAccess;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import net.minecraft.core.HolderLookup;
import net.minecraft.nbt.CompoundTag;
import net.minecraft.network.chat.Component;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Shadow;
import org.spongepowered.asm.mixin.Unique;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

import java.util.List;

@Mixin(value = KineticBlockEntity.class, remap = false)
public abstract class KineticBlockEntityMixin implements DynamicKineticBlockEntityAccess {

    @Shadow
    protected float speed;

    @Shadow
    protected boolean overStressed;

    @Shadow
    private int flickerTally;

    @Shadow
    public abstract void onSpeedChanged(float prevSpeed);

    @Unique
    private float cdt$gearRatio = 1.0f;

    @Unique
    private float cdt$lastLocalTorque = 0.0f;

    @Unique
    private float cdt$lastTransmittedTorque = 0.0f;

    @Unique
    private float cdt$accelRpmPerSec = 0.0f;

    @Unique
    private boolean cdt$stalled = false;

    @Unique
    private float cdt$networkInertia = 0.0f;

    @Unique
    private float cdt$networkNetTorque = 0.0f;

    @Unique
    private long cdt$dynamicNetworkId = 0L;

    @Unique
    private boolean cdt$inertiaAnchor = false;

    @Unique
    private float cdt$dynamicAngleDeg = 0.0f;

    @Unique
    private boolean cdt$hasDynamicAngle = false;

    @Unique
    private float cdt$networkBaseRpm = 0.0f;

    @Unique
    private float cdt$lastClientSentSpeed = Float.NaN;

    @Unique
    private float cdt$lastOnSpeedChangedSpeed = Float.NaN;

    @Unique
    private int cdt$ticksSinceClientSend = 0;

    @Override
    public void cdt$setDynamicSpeed(float speedRpm) {
        float prev = this.speed;
        if (Math.abs(prev - speedRpm) < 1.0e-4f) {
            return;
        }
        this.speed = speedRpm;
        this.overStressed = false;
        this.flickerTally = 0;

        boolean crossedZero = (prev == 0.0f && speedRpm != 0.0f)
                || (prev != 0.0f && speedRpm == 0.0f)
                || (prev * speedRpm < 0.0f);
        boolean firstNotify = Float.isNaN(cdt$lastOnSpeedChangedSpeed);
        if (firstNotify || crossedZero || Math.abs(speedRpm - cdt$lastOnSpeedChangedSpeed) >= 0.5f) {
            cdt$lastOnSpeedChangedSpeed = speedRpm;
            this.onSpeedChanged(prev);
        }
    }

    @Override
    public void cdt$syncSpeedToVanillaClientsIfNeeded(int minIntervalTicks, float minSpeedDeltaRpm) {
        KineticBlockEntity self = (KineticBlockEntity) (Object) this;
        if (self.getLevel() == null || self.getLevel().isClientSide || self.isRemoved()) {
            return;
        }
        cdt$ticksSinceClientSend++;
        float cur = this.speed;
        boolean firstSend = Float.isNaN(cdt$lastClientSentSpeed);
        boolean crossedZeroOrSign = !firstSend && (
                (cdt$lastClientSentSpeed == 0.0f && cur != 0.0f)
                        || (cdt$lastClientSentSpeed != 0.0f && cur == 0.0f)
                        || (cdt$lastClientSentSpeed * cur < 0.0f)
        );
        float delta = firstSend ? Float.MAX_VALUE : Math.abs(cur - cdt$lastClientSentSpeed);

        if (firstSend || crossedZeroOrSign || (cdt$ticksSinceClientSend >= minIntervalTicks && delta >= minSpeedDeltaRpm)
                || (cdt$ticksSinceClientSend >= 20 && delta >= 0.1f)) {
            cdt$lastClientSentSpeed = cur;
            cdt$ticksSinceClientSend = 0;
            // Standard vanilla BlockEntity update packet: vanilla Create clients WITHOUT this mod
            // read "Speed" and immediately update Flywheel visuals & Speedometer/Stressometer gauges!
            KineticBlockEntity target = com.dynamictorque.compat.aeronautics.AeronauticsCompat.getSyncTarget(self);
            if (target != null && !target.isRemoved()) {
                target.sendData();
            }
        }
    }

    @Override
    public void cdt$forceSyncToVanillaClients() {
        KineticBlockEntity self = (KineticBlockEntity) (Object) this;
        if (self.getLevel() == null || self.getLevel().isClientSide || self.isRemoved()) {
            return;
        }
        cdt$lastClientSentSpeed = this.speed;
        cdt$ticksSinceClientSend = 0;
        KineticBlockEntity target = com.dynamictorque.compat.aeronautics.AeronauticsCompat.getSyncTarget(self);
        if (target != null && !target.isRemoved()) {
            target.sendData();
        }
    }

    @Override
    public float cdt$getDynamicGearRatio() {
        return cdt$gearRatio;
    }

    @Override
    public void cdt$setDynamicGearRatio(float ratio) {
        this.cdt$gearRatio = ratio;
    }

    @Override
    public float cdt$getLastLocalTorquePNm() {
        return cdt$lastLocalTorque;
    }

    @Override
    public void cdt$setLastLocalTorquePNm(float torquePNm) {
        this.cdt$lastLocalTorque = torquePNm;
    }

    @Override
    public float cdt$getLastTransmittedTorquePNm() {
        return cdt$lastTransmittedTorque;
    }

    @Override
    public void cdt$setLastTransmittedTorquePNm(float torquePNm) {
        this.cdt$lastTransmittedTorque = torquePNm;
    }

    @Override
    public float cdt$getDynamicAccelRpmPerSec() {
        return cdt$accelRpmPerSec;
    }

    @Override
    public void cdt$setDynamicAccelRpmPerSec(float accelRpmPerSec) {
        this.cdt$accelRpmPerSec = accelRpmPerSec;
    }

    @Override
    public boolean cdt$isDynamicStalled() {
        return cdt$stalled;
    }

    @Override
    public void cdt$setDynamicStalled(boolean stalled) {
        this.cdt$stalled = stalled;
    }

    @Override
    public float cdt$getNetworkEffectiveInertia() {
        return cdt$networkInertia;
    }

    @Override
    public void cdt$setNetworkEffectiveInertia(float inertiaKpgM2) {
        this.cdt$networkInertia = inertiaKpgM2;
    }

    @Override
    public float cdt$getNetworkNetTorque() {
        return cdt$networkNetTorque;
    }

    @Override
    public void cdt$setNetworkNetTorque(float netTorquePNm) {
        this.cdt$networkNetTorque = netTorquePNm;
    }

    @Override
    public long cdt$getDynamicNetworkId() {
        return cdt$dynamicNetworkId;
    }

    @Override
    public void cdt$setDynamicNetworkId(long networkId) {
        this.cdt$dynamicNetworkId = networkId;
    }

    @Override
    public boolean cdt$isInertiaAnchor() {
        return cdt$inertiaAnchor;
    }

    @Override
    public void cdt$setInertiaAnchor(boolean anchor) {
        this.cdt$inertiaAnchor = anchor;
    }

    @Override
    public float cdt$getDynamicAngleDeg() {
        return cdt$dynamicAngleDeg;
    }

    @Override
    public void cdt$setDynamicAngleDeg(float angleDeg) {
        this.cdt$dynamicAngleDeg = angleDeg;
        this.cdt$hasDynamicAngle = true;
    }

    @Override
    public boolean cdt$hasDynamicAngle() {
        return cdt$hasDynamicAngle;
    }

    @Override
    public float cdt$getNetworkBaseRpm() {
        return cdt$networkBaseRpm;
    }

    @Override
    public void cdt$setNetworkBaseRpm(float baseRpm) {
        this.cdt$networkBaseRpm = baseRpm;
    }

    /**
     * Write lightweight diagnostic & shared network phase tags inside standard client update NBT.
     * Vanilla clients without this mod cleanly ignore unknown NBT keys, while singleplayer or
     * clients that optionally have this mod get 100% locked shaft/cogwheel alignment and Goggles stats!
     */
    @Inject(method = "write", at = @At("TAIL"))
    private void cdt$writeOptionalDiagnostics(CompoundTag compound, HolderLookup.Provider registries, boolean clientPacket, CallbackInfo ci) {
        if (clientPacket && cdt$dynamicNetworkId != 0L) {
            compound.putLong("cdt_nid", cdt$dynamicNetworkId);
            compound.putFloat("cdt_gr", cdt$gearRatio);
            compound.putFloat("cdt_bs", cdt$networkBaseRpm);
            compound.putFloat("cdt_tq", cdt$lastLocalTorque);
            compound.putFloat("cdt_tr", cdt$lastTransmittedTorque);
            compound.putFloat("cdt_acc", cdt$accelRpmPerSec);
            compound.putFloat("cdt_in", cdt$networkInertia);
            compound.putFloat("cdt_nt", cdt$networkNetTorque);
            if (cdt$hasDynamicAngle) compound.putFloat("cdt_ang", cdt$dynamicAngleDeg);
            if (cdt$stalled) compound.putBoolean("cdt_st", true);
            if (cdt$inertiaAnchor) compound.putBoolean("cdt_ia", true);
        }
    }

    @Inject(method = "read", at = @At("TAIL"))
    private void cdt$readOptionalDiagnostics(CompoundTag compound, HolderLookup.Provider registries, boolean clientPacket, CallbackInfo ci) {
        if (clientPacket && compound.contains("cdt_in")) {
            cdt$dynamicNetworkId = compound.getLong("cdt_nid");
            cdt$gearRatio = compound.contains("cdt_gr") ? compound.getFloat("cdt_gr") : 1.0f;
            cdt$networkBaseRpm = compound.getFloat("cdt_bs");
            cdt$lastLocalTorque = compound.getFloat("cdt_tq");
            cdt$lastTransmittedTorque = compound.getFloat("cdt_tr");
            cdt$accelRpmPerSec = compound.getFloat("cdt_acc");
            cdt$networkInertia = compound.getFloat("cdt_in");
            cdt$networkNetTorque = compound.getFloat("cdt_nt");
            cdt$stalled = compound.getBoolean("cdt_st");
            cdt$inertiaAnchor = compound.getBoolean("cdt_ia");
            if (compound.contains("cdt_ang")) {
                cdt$dynamicAngleDeg = compound.getFloat("cdt_ang");
                cdt$hasDynamicAngle = true;
            }
        }
    }

    @Inject(method = "initialize", at = @At("TAIL"))
    private void cdt$attachOnInitialize(CallbackInfo ci) {
        if (!DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        KineticBlockEntity self = (KineticBlockEntity) (Object) this;
        if (self.getLevel() != null && !self.getLevel().isClientSide) {
            com.dynamictorque.compat.aeronautics.AeronauticsCompat.trackIfSwivelBearing(self);
            com.dynamictorque.kinetics.DynamicNetworkManager.onBlockAddedToWorld(self.getLevel(), self);
        }
    }

    @Inject(method = "isSource", at = @At("HEAD"), cancellable = true)
    private void cdt$phantomInertiaSource(CallbackInfoReturnable<Boolean> cir) {
        if (cdt$inertiaAnchor && DynamicTorqueConfig.SERVER.enabled.get()) {
            cir.setReturnValue(true);
        }
    }

    @Inject(method = "validateKinetics", at = @At("HEAD"), cancellable = true)
    private void cdt$protectDynamicNetworksFromValidationWipe(CallbackInfo ci) {
        if (!DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        KineticBlockEntity self = (KineticBlockEntity) (Object) this;
        if (cdt$dynamicNetworkId != 0L && self.getLevel() != null && !self.getLevel().isClientSide) {
            if (com.dynamictorque.kinetics.DynamicNetworkManager.isBlockActivelyManaged(self.getLevel(), self)) {
                ci.cancel();
            } else {
                cdt$dynamicNetworkId = 0L;
                cdt$inertiaAnchor = false;
                cdt$accelRpmPerSec = 0.0f;
                cdt$stalled = false;
                if (this.speed != 0.0f && self.getGeneratedSpeed() == 0.0f) {
                    this.speed = 0.0f;
                    cdt$forceSyncToVanillaClients();
                }
            }
        }
    }

    @Inject(method = "isOverStressed", at = @At("HEAD"), cancellable = true)
    private void cdt$disableBinaryOverstress(CallbackInfoReturnable<Boolean> cir) {
        if (DynamicTorqueConfig.SERVER.enabled.get()) {
            cir.setReturnValue(false);
        }
    }

    @Inject(method = "addToGoggleTooltip", at = @At("RETURN"), cancellable = true)
    private void cdt$appendDynamicTorqueTooltip(List<Component> tooltip, boolean isPlayerSneaking, CallbackInfoReturnable<Boolean> cir) {
        if (!DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        KineticBlockEntity self = (KineticBlockEntity) (Object) this;
        boolean added = GogglesTooltipHandler.appendKineticTooltip(self, tooltip, isPlayerSneaking);
        if (added) {
            cir.setReturnValue(true);
        }
    }
}
