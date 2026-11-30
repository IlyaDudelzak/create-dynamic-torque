package com.dynamictorque.physics;

/**
 * Models generator torque as a function of local rotational speed relative to the generator's
 * vanilla ("normal") unloaded speed omega_0:
 *
 * Let x = localRpm / normalRpm (signed along the generator's natural drive direction):
 * - x <= stallSpeedRatio (default 0.25): torque clamps at maxTorque = tau_0 * stallSpeedRatio^(-log2(k))
 *   (for k = 1.8, stallSpeedRatio = 0.25 => maxTorque = 3.24 * tau_0; prevents division by zero on cold start).
 * - stallSpeedRatio < x <= 1.0: tau(x) = tau_0 * x^(-log2(k))
 *   (at x = 0.5 => tau = k * tau_0 = 1.8 * tau_0; at x = 1.0 => tau = tau_0).
 * - 1.0 < x <= zeroTorqueSpeedRatio (default 2.0): linear falloff from tau_0 to 0.
 * - x > zeroTorqueSpeedRatio: negative braking torque (generator resists overspeeding).
 */
public final class GeneratorTorqueCurve {
    private static final double LN_2 = Math.log(2.0);

    private final double lowSpeedMultiplier;       // k at x = 0.5 (default 1.8, clamped to [1.0, 2.0])
    private final double stallSpeedRatio;          // x_stall (default 0.25)
    private final double zeroTorqueSpeedRatio;     // x_zero (default 2.0)
    private final double overspeedBrakeMultiplier; // brake slope multiplier for x > x_zero (default 1.0)
    private final double lowSpeedExponent;         // alpha = log2(k)
    private final double maxTorqueFactor;          // stallSpeedRatio^(-alpha)

    public GeneratorTorqueCurve(
            double lowSpeedMultiplier,
            double stallSpeedRatio,
            double zeroTorqueSpeedRatio,
            double overspeedBrakeMultiplier
    ) {
        this.lowSpeedMultiplier = Math.max(1.0, Math.min(2.0, lowSpeedMultiplier));
        this.stallSpeedRatio = Math.max(0.05, Math.min(0.9, stallSpeedRatio));
        this.zeroTorqueSpeedRatio = Math.max(1.05, zeroTorqueSpeedRatio);
        this.overspeedBrakeMultiplier = Math.max(0.1, overspeedBrakeMultiplier);
        this.lowSpeedExponent = Math.log(this.lowSpeedMultiplier) / LN_2;
        this.maxTorqueFactor = Math.pow(this.stallSpeedRatio, -this.lowSpeedExponent);
    }

    public static GeneratorTorqueCurve defaults() {
        return new GeneratorTorqueCurve(1.8, 0.25, 2.0, 1.0);
    }

    public double getLowSpeedMultiplier() {
        return lowSpeedMultiplier;
    }

    public double getStallSpeedRatio() {
        return stallSpeedRatio;
    }

    public double getZeroTorqueSpeedRatio() {
        return zeroTorqueSpeedRatio;
    }

    public double getOverspeedBrakeMultiplier() {
        return overspeedBrakeMultiplier;
    }

    public double getMaxTorqueFactor() {
        return maxTorqueFactor;
    }

    /**
     * Evaluates dimensionless torque factor tau(x) / tau_0 for speed ratio x = localRpm / normalRpm.
     */
    public double evaluateFactor(double speedRatioX) {
        if (!Double.isFinite(speedRatioX)) {
            return 0.0;
        }
        if (speedRatioX <= stallSpeedRatio) {
            return maxTorqueFactor;
        }
        if (speedRatioX <= 1.0) {
            return Math.pow(speedRatioX, -lowSpeedExponent);
        }
        double linear = 1.0 - (speedRatioX - 1.0) / (zeroTorqueSpeedRatio - 1.0);
        if (speedRatioX > zeroTorqueSpeedRatio) {
            return linear * overspeedBrakeMultiplier;
        }
        return linear;
    }

    /**
     * Computes actual torque (in pN*m) delivered in the generator's natural drive direction.
     *
     * @param nominalTorquePNm  tau_0 = vanillaSU / normalRpm (equals calculateAddedStressCapacity())
     * @param normalRpmAbs      |getGeneratedSpeed()| > 0
     * @param alignedLocalRpm   local shaft speed projected onto generator's natural drive direction
     */
    public double computeTorque(double nominalTorquePNm, double normalRpmAbs, double alignedLocalRpm) {
        if (nominalTorquePNm <= 0.0 || normalRpmAbs <= 1.0e-6) {
            return 0.0;
        }
        double x = alignedLocalRpm / normalRpmAbs;
        return nominalTorquePNm * evaluateFactor(x);
    }

    /**
     * Computes the non-negative damping slope |d(tau)/d(omega_rad_per_sec)| for semi-implicit stability.
     * Since tau(omega) is monotonically non-increasing, d(tau)/d(omega) <= 0 everywhere.
     */
    public double computeDampingSlopeRad(double nominalTorquePNm, double normalRpmAbs, double alignedLocalRpm) {
        if (nominalTorquePNm <= 0.0 || normalRpmAbs <= 1.0e-6) {
            return 0.0;
        }
        double x = alignedLocalRpm / normalRpmAbs;
        double dFactorDx;
        if (x <= stallSpeedRatio) {
            dFactorDx = 0.0;
        } else if (x <= 1.0) {
            dFactorDx = lowSpeedExponent * Math.pow(x, -lowSpeedExponent - 1.0);
        } else if (x <= zeroTorqueSpeedRatio) {
            dFactorDx = 1.0 / (zeroTorqueSpeedRatio - 1.0);
        } else {
            dFactorDx = overspeedBrakeMultiplier / (zeroTorqueSpeedRatio - 1.0);
        }
        double normalOmegaRad = RotationalUnits.rpmToRadPerSec(normalRpmAbs);
        return (nominalTorquePNm * dFactorDx) / normalOmegaRad;
    }
}
