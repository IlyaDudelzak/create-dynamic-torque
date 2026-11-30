package com.dynamictorque.mixin;

import org.objectweb.asm.tree.ClassNode;
import org.spongepowered.asm.mixin.extensibility.IMixinConfigPlugin;
import org.spongepowered.asm.mixin.extensibility.IMixinInfo;

import java.util.List;
import java.util.Set;

/**
 * Mixin plugin that conditionally loads Create: Aeronautics compatibility mixins
 * only when the target Aeronautics/Sable classes are present on the classpath.
 */
public class DynamicTorqueMixinPlugin implements IMixinConfigPlugin {
    @Override
    public void onLoad(String mixinPackage) {
    }

    @Override
    public String getRefMapperConfig() {
        return null;
    }

    @Override
    public boolean shouldApplyMixin(String targetClassName, String mixinClassName) {
        if (mixinClassName.contains(".aeronautics.")) {
            return isClassPresent(targetClassName);
        }
        return true;
    }

    private static boolean isClassPresent(String className) {
        try {
            if (org.spongepowered.asm.service.MixinService.getService()
                    .getBytecodeProvider().getClassNode(className) != null) {
                return true;
            }
        } catch (Throwable ignored) {
        }
        String resource = className.replace('.', '/') + ".class";
        ClassLoader cl = DynamicTorqueMixinPlugin.class.getClassLoader();
        if (cl != null && cl.getResource(resource) != null) {
            return true;
        }
        ClassLoader ctx = Thread.currentThread().getContextClassLoader();
        return ctx != null && ctx.getResource(resource) != null;
    }

    @Override
    public void acceptTargets(Set<String> myTargets, Set<String> otherTargets) {
    }

    @Override
    public List<String> getMixins() {
        return null;
    }

    @Override
    public void preApply(String targetClassName, ClassNode targetClass, String mixinClassName, IMixinInfo mixinInfo) {
    }

    @Override
    public void postApply(String targetClassName, ClassNode targetClass, String mixinClassName, IMixinInfo mixinInfo) {
    }
}
