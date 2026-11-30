package com.dynamictorque.kinetics;

import com.simibubi.create.content.contraptions.bearing.MechanicalBearingBlockEntity;
import com.simibubi.create.content.contraptions.bearing.WindmillBearingBlockEntity;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import com.simibubi.create.content.kinetics.belt.BeltBlockEntity;
import com.simibubi.create.content.kinetics.crank.HandCrankBlockEntity;
import com.simibubi.create.content.kinetics.crusher.CrushingWheelBlockEntity;
import com.simibubi.create.content.kinetics.flywheel.FlywheelBlockEntity;
import com.simibubi.create.content.kinetics.millstone.MillstoneBlockEntity;
import com.simibubi.create.content.kinetics.mixer.MechanicalMixerBlockEntity;
import com.simibubi.create.content.kinetics.press.MechanicalPressBlockEntity;
import com.simibubi.create.content.kinetics.simpleRelays.CogWheelBlock;
import com.simibubi.create.content.kinetics.steamEngine.PoweredShaftBlockEntity;
import com.simibubi.create.content.kinetics.waterwheel.LargeWaterWheelBlockEntity;
import com.simibubi.create.content.kinetics.waterwheel.WaterWheelBlockEntity;
import net.minecraft.core.registries.BuiltInRegistries;
import net.minecraft.resources.ResourceLocation;
import net.minecraft.world.level.block.Block;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Provides moment of inertia (angular mass I in kpg*m^2) for every kinetic block entity.
 * Supports datapack/runtime overrides per block ResourceLocation and physics-informed defaults.
 */
public final class InertiaRegistry {
    private static final Map<ResourceLocation, Double> BLOCK_OVERRIDES = new ConcurrentHashMap<>();

    private InertiaRegistry() {
    }

    public static void clearOverrides() {
        BLOCK_OVERRIDES.clear();
    }

    public static void registerOverride(ResourceLocation blockId, double inertiaKpgM2) {
        if (inertiaKpgM2 > 0.0) {
            BLOCK_OVERRIDES.put(blockId, inertiaKpgM2);
        }
    }

    public static double getInertiaKpgM2(KineticBlockEntity be) {
        if (be == null) {
            return 0.5;
        }
        Block block = be.getBlockState().getBlock();
        ResourceLocation id = BuiltInRegistries.BLOCK.getKey(block);
        Double override = BLOCK_OVERRIDES.get(id);
        if (override != null) {
            return override;
        }

        // High-inertia energy storage & generators
        if (be instanceof FlywheelBlockEntity) {
            return 200.0;
        }
        if (be instanceof LargeWaterWheelBlockEntity) {
            return 80.0;
        }
        if (be instanceof WaterWheelBlockEntity) {
            return 25.0;
        }
        if (be instanceof PoweredShaftBlockEntity) {
            // Steam engine powered shaft: scale inertia gently with capacity (boiler size)
            float cap = Math.max(0.0f, be.calculateAddedStressCapacity());
            return 25.0 + cap * 0.12;
        }
        if (be instanceof WindmillBearingBlockEntity) {
            float genSpeed = Math.max(1.0f, Math.abs(be.getGeneratedSpeed()));
            return 25.0 + genSpeed * 12.0;
        }
        if (be instanceof HandCrankBlockEntity) {
            return 1.5;
        }

        // Heavy processing machines
        if (be instanceof CrushingWheelBlockEntity) {
            return 28.0;
        }
        if (be instanceof MillstoneBlockEntity) {
            return 14.0;
        }
        if (be instanceof MechanicalPressBlockEntity || be instanceof MechanicalMixerBlockEntity) {
            return 6.0;
        }
        if (be instanceof MechanicalBearingBlockEntity) {
            return 10.0;
        }
        if (be instanceof BeltBlockEntity) {
            return 1.2;
        }

        // Cogwheels
        if (block instanceof CogWheelBlock cog) {
            return cog.isLargeCog() ? 2.5 : 0.8;
        }

        // Create: Aeronautics / Offroad / Simulated blocks matched cleanly by path if present
        String path = id.getPath();
        if (path.contains("propeller_bearing")) {
            return 18.0;
        }
        if (path.contains("propeller")) {
            return 6.0;
        }
        if (path.contains("swivel_bearing")) {
            return 8.0;
        }
        if (path.contains("wheel_mount")) {
            return 12.0;
        }
        if (path.contains("torsion_spring")) {
            return 4.0;
        }
        if (path.contains("clutch")) {
            return 2.0;
        }

        // Default shaft / gearbox / small kinetic block
        return 0.5;
    }
}
