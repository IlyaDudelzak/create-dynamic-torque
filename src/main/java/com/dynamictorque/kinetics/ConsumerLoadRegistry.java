package com.dynamictorque.kinetics;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.simibubi.create.content.fluids.pump.PumpBlockEntity;
import com.simibubi.create.content.kinetics.base.BlockBreakingKineticBlockEntity;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import com.simibubi.create.content.kinetics.crusher.CrushingWheelBlockEntity;
import com.simibubi.create.content.kinetics.deployer.DeployerBlockEntity;
import com.simibubi.create.content.kinetics.drill.DrillBlockEntity;
import com.simibubi.create.content.kinetics.fan.EncasedFanBlockEntity;
import com.simibubi.create.content.kinetics.mechanicalArm.ArmBlockEntity;
import com.simibubi.create.content.kinetics.millstone.MillstoneBlockEntity;
import com.simibubi.create.content.kinetics.mixer.MechanicalMixerBlockEntity;
import com.simibubi.create.content.kinetics.press.MechanicalPressBlockEntity;
import com.simibubi.create.content.kinetics.saw.SawBlockEntity;
import net.minecraft.world.item.ItemStack;

import java.lang.reflect.Field;

/**
 * Determines each consumer block's dynamic torque load multiplier:
 * - Idle machines draw idleConsumerTorqueFactor (default 25%) of their vanilla SU/RPM torque.
 * - Actively processing machines draw 100% (and Mechanical Press strikes draw pressImpactTorqueMultiplier,
 *   making Flywheels genuinely valuable for absorbing impact peaks!).
 */
public final class ConsumerLoadRegistry {
    private static final Field DEPLOYER_TIMER_FIELD = findField(DeployerBlockEntity.class, "timer");
    private static final Field ARM_HELD_ITEM_FIELD = findField(ArmBlockEntity.class, "heldItem");
    private static final Field DESTROY_PROGRESS_FIELD = findField(BlockBreakingKineticBlockEntity.class, "destroyProgress");

    private ConsumerLoadRegistry() {
    }

    private static Field findField(Class<?> owner, String name) {
        try {
            Field f = owner.getDeclaredField(name);
            f.setAccessible(true);
            return f;
        } catch (Throwable ignored) {
            return null;
        }
    }

    public static double getLoadFactor(KineticBlockEntity be) {
        double idle = DynamicTorqueConfig.SERVER.idleConsumerTorqueFactor.get();
        if (idle >= 0.999) {
            return 1.0;
        }

        // Mechanical Press: idle 25%, active impact 125% during press stroke!
        if (be instanceof MechanicalPressBlockEntity press) {
            if (press.pressingBehaviour != null && press.pressingBehaviour.running) {
                return DynamicTorqueConfig.SERVER.pressImpactTorqueMultiplier.get();
            }
            return idle;
        }

        // Mechanical Mixer: running flag
        if (be instanceof MechanicalMixerBlockEntity mixer) {
            return mixer.running ? 1.0 : idle;
        }

        // Millstone: timer > 0 when grinding
        if (be instanceof MillstoneBlockEntity mill) {
            return mill.timer > 0 ? 1.0 : idle;
        }

        // Mechanical Saw: processing item or breaking tree/block
        if (be instanceof SawBlockEntity saw) {
            boolean working = (saw.inventory != null && !saw.inventory.isEmpty()) || isBreakingBlock(saw);
            return working ? 1.0 : idle;
        }

        // Mechanical Drill: actively breaking a block
        if (be instanceof DrillBlockEntity drill) {
            return isBreakingBlock(drill) ? 1.0 : idle;
        }

        // Deployer: actively extending/using
        if (be instanceof DeployerBlockEntity deployer) {
            return getIntField(DEPLOYER_TIMER_FIELD, deployer) > 0 ? 1.0 : idle;
        }

        // Mechanical Arm: moving/carrying
        if (be instanceof ArmBlockEntity arm) {
            ItemStack held = getItemStackField(ARM_HELD_ITEM_FIELD, arm);
            return (held != null && !held.isEmpty()) ? 1.0 : idle;
        }

        // Encased Fan & Pump: always move air/fluid proportional to speed (always loaded when running)
        if (be instanceof EncasedFanBlockEntity || be instanceof PumpBlockEntity) {
            return 1.0;
        }

        // Crushing Wheel: always has heavy drum resistance, higher when crushing
        if (be instanceof CrushingWheelBlockEntity) {
            return Math.max(idle, 0.5);
        }

        // Swivel Bearing side cogwheel: its real physical load comes dynamically from the attached
        // Sable contraption via AngularCouplingSpec, so keep intrinsic bearing friction very light!
        if (com.dynamictorque.compat.aeronautics.AeronauticsCompat.isSwivelBearingCogwheel(be)) {
            return 0.05;
        }

        // Unknown / addon consumers: default to full nominal torque to preserve balance
        return 1.0;
    }

    private static boolean isBreakingBlock(BlockBreakingKineticBlockEntity be) {
        return getIntField(DESTROY_PROGRESS_FIELD, be) > 0;
    }

    private static int getIntField(Field field, Object instance) {
        if (field == null) return 0;
        try {
            return field.getInt(instance);
        } catch (Throwable ignored) {
            return 0;
        }
    }

    private static ItemStack getItemStackField(Field field, Object instance) {
        if (field == null) return ItemStack.EMPTY;
        try {
            Object val = field.get(instance);
            return val instanceof ItemStack stack ? stack : ItemStack.EMPTY;
        } catch (Throwable ignored) {
            return ItemStack.EMPTY;
        }
    }
}
