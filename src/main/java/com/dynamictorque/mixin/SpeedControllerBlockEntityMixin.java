package com.dynamictorque.mixin;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.physics.RotationalSolver;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import com.simibubi.create.content.kinetics.speedController.SpeedControllerBlockEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

/**
 * Turns Create's Rotation Speed Controller into an Asymmetric CVT:
 * - Tries to hold the configured target speed on the output side.
 * - Allows deep speed reduction (e.g. 256 RPM -> 1 RPM, down to minUnderdriveRatio = 1/256).
 * - Limits speed-up (overdrive) to maxOverdriveRatio (default 4.0x, so 1 RPM cannot become 256 RPM).
 */
@Mixin(value = SpeedControllerBlockEntity.class, remap = false)
public abstract class SpeedControllerBlockEntityMixin {

    @Inject(method = "getConveyedSpeed", at = @At("HEAD"), cancellable = true)
    private static void cdt$applyAsymmetricCvtConveyedSpeed(
            KineticBlockEntity cogWheel,
            KineticBlockEntity speedControllerIn,
            boolean targetingController,
            CallbackInfoReturnable<Float> cir
    ) {
        if (!DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        if (!(speedControllerIn instanceof SpeedControllerBlockEntity sc) || sc.targetSpeed == null) {
            return;
        }

        double targetRpm = sc.targetSpeed.getValue();
        if (Math.abs(targetRpm) < 1e-4) {
            cir.setReturnValue(0.0f);
            return;
        }

        double minUnder = DynamicTorqueConfig.SERVER.cvtMinUnderdriveRatio.get();
        double maxOver = DynamicTorqueConfig.SERVER.cvtMaxOverdriveRatio.get();

        if (!targetingController) {
            // Driving from controller shaft -> large cogwheel output
            double inputRpm = sc.getSpeed();
            if (Math.abs(inputRpm) < 1e-4) {
                inputRpm = sc.getTheoreticalSpeed();
            }
            double ratio = RotationalSolver.computeAsymmetricCvtRatio(inputRpm, targetRpm, minUnder, maxOver);
            cir.setReturnValue((float) (inputRpm * ratio));
        } else {
            // Driving from large cogwheel -> controller shaft
            double inputRpm = cogWheel.getSpeed();
            if (Math.abs(inputRpm) < 1e-4) {
                inputRpm = cogWheel.getTheoreticalSpeed();
            }
            double ratio = RotationalSolver.computeAsymmetricCvtRatio(inputRpm, targetRpm, minUnder, maxOver);
            cir.setReturnValue((float) (inputRpm * ratio));
        }
    }
}
