package com.dynamictorque.mixin;

import com.simibubi.create.content.kinetics.RotationPropagator;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.gen.Invoker;

import java.util.List;

/**
 * Exposes Create's exact internal rotation speed modifier & connected-neighbor graph methods
 * so DynamicKineticNetwork computes 100% accurate gear ratios for all cogs, belts, chains, gearboxes, and addons.
 */
@Mixin(value = RotationPropagator.class, remap = false)
public interface RotationPropagatorAccessor {

    @Invoker("getRotationSpeedModifier")
    static float invokeGetRotationSpeedModifier(KineticBlockEntity from, KineticBlockEntity to) {
        throw new AssertionError();
    }

    @Invoker("getConnectedNeighbours")
    static List<KineticBlockEntity> invokeGetConnectedNeighbours(KineticBlockEntity te) {
        throw new AssertionError();
    }
}
