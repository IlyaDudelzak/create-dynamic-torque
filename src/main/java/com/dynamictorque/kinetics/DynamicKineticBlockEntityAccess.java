package com.dynamictorque.kinetics;

/**
 * Duck interface injected into Create's KineticBlockEntity via Mixin.
 * Enables pure server-side dynamic speed updates with throttled vanilla sendData() sync
 * (visible to vanilla Create clients without this mod installed!), phantom inertia anchoring,
 * and optional NBT-backed diagnostics for singleplayer/installed clients.
 */
public interface DynamicKineticBlockEntityAccess {
    void cdt$setDynamicSpeed(float speedRpm);

    /**
     * Sends a standard vanilla BlockEntity update packet (sendData()) when speed changed meaningfully
     * or crossed zero/sign, so vanilla Create clients WITHOUT this mod see live dynamic RPM changes!
     */
    void cdt$syncSpeedToVanillaClientsIfNeeded(int minIntervalTicks, float minSpeedDeltaRpm);

    void cdt$forceSyncToVanillaClients();

    float cdt$getDynamicGearRatio();

    void cdt$setDynamicGearRatio(float ratio);

    float cdt$getLastLocalTorquePNm();

    void cdt$setLastLocalTorquePNm(float torquePNm);

    float cdt$getLastTransmittedTorquePNm();

    void cdt$setLastTransmittedTorquePNm(float torquePNm);

    float cdt$getDynamicAccelRpmPerSec();

    void cdt$setDynamicAccelRpmPerSec(float accelRpmPerSec);

    boolean cdt$isDynamicStalled();

    void cdt$setDynamicStalled(boolean stalled);

    float cdt$getNetworkEffectiveInertia();

    void cdt$setNetworkEffectiveInertia(float inertiaKpgM2);

    float cdt$getNetworkNetTorque();

    void cdt$setNetworkNetTorque(float netTorquePNm);

    long cdt$getDynamicNetworkId();

    void cdt$setDynamicNetworkId(long networkId);

    boolean cdt$isInertiaAnchor();

    void cdt$setInertiaAnchor(boolean anchor);

    float cdt$getDynamicAngleDeg();

    void cdt$setDynamicAngleDeg(float angleDeg);

    boolean cdt$hasDynamicAngle();

    float cdt$getNetworkBaseRpm();

    void cdt$setNetworkBaseRpm(float baseRpm);
}
