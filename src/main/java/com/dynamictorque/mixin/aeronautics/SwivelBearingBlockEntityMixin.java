package com.dynamictorque.mixin.aeronautics;

import com.dynamictorque.config.DynamicTorqueConfig;
import dev.ryanhcode.sable.api.physics.constraint.RotaryConstraintHandle;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Shadow;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/**
 * Optional mixin for Create: Aeronautics (Simulated) SwivelBearingBlockEntity.
 *
 * Vanilla Simulated drives locked swivel bearings with a stiff absolute-velocity position servo
 * (damping = 40 * I_body toward omega_body = 0), which continuously burns rotational kinetic energy
 * when a contraption and flywheel coast together.
 *
 * When Dynamic Torque's Aeronautics integration is enabled, we keep the RotaryConstraintHandle as a
 * zero-damping free hinge (holding axis alignment rigidly) and apply exact equal-and-opposite physical
 * angular impulses (+J on the kinetic network, -J on the Sable rigid body) in RotationalSolver,
 * conserving total angular momentum and energy!
 */
@Mixin(targets = "dev.simulated_team.simulated.content.blocks.swivel_bearing.SwivelBearingBlockEntity", remap = false)
public abstract class SwivelBearingBlockEntityMixin {

    @Shadow
    private RotaryConstraintHandle handle;

    @Shadow
    public abstract boolean isAssembled();

    @Shadow
    private boolean isLocking() {
        throw new AssertionError();
    }

    @Shadow
    private void validateConstraintHandle() {
        throw new AssertionError();
    }

    @Inject(method = "updateServoCoefficients", at = @At("HEAD"), cancellable = true)
    private void cdt$useConservativeHingeInsteadOfDampingServo(CallbackInfo ci) {
        if (!DynamicTorqueConfig.SERVER.enabled.get()
                || !DynamicTorqueConfig.SERVER.enableAeronauticsIntegration.get()) {
            return;
        }
        this.validateConstraintHandle();
        if (!this.isAssembled() || this.handle == null) {
            ci.cancel();
            return;
        }
        if (this.isLocking()) {
            // Zero-damping free hinge on the rotary axis: Dynamic Torque's equal-and-opposite
            // impulse solver supplies the real physical torque between network & contraption!
            this.handle.setMotor(RotaryConstraintHandle.DEFAULT_AXIS, 0.0, 0.0, 0.0, false, 0.0);
            this.handle.setContactsEnabled(false);
            ci.cancel();
        }
    }
}
