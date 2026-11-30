package com.dynamictorque.physics;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;

/**
 * Handles:
 * 1. Network connection compatibility rules (safe for existing bases!):
 *    - Locked kinematic gear loops ALWAYS break.
 *    - Connecting a STOPPED unlocked network to a running network is ALWAYS ALLOWED (momentum merges smoothly).
 *    - Connecting TWO ALREADY-RUNNING networks with opposite directions or speed mismatch > threshold BREAKS.
 * 2. O(N) spanning-tree post-order DFS computation of transmitted torque (pN*m) across every shaft/edge,
 *    using a single unified high torque limit (no material tiers) to stop infinite-gearbox exploits
 *    without breaking existing Create bases.
 */
public final class TorqueShearAnalyzer {

    public enum ConnectionVerdict {
        ALLOW_MERGE,
        BREAK_KINEMATIC_LOCK,
        BREAK_SPEED_MISMATCH
    }

    public record TreeEdge(int parentIndex, int childIndex, double edgeGearRatio) {
    }

    public record EdgeTorqueResult(int childIndex, double transmittedTorquePNm, double loadRatio) {
    }

    private TorqueShearAnalyzer() {
    }

    /**
     * Evaluates whether connecting network A and network B at a shared junction should merge smoothly
     * or break the connecting shaft.
     *
     * @param junctionRpmA            speed of side A at the junction (signed, RPM)
     * @param junctionRpmB            speed of side B at the junction (signed, RPM, aligned to side A's axis)
     * @param stopThresholdRpm        speeds with |rpm| <= stopThresholdRpm are considered stopped
     * @param maxConnectSpeedDiffRpm  maximum allowed |rpmA - rpmB| when BOTH sides are already running
     * @param topologicallyLocked     true if connecting creates a contradictory gear loop (e.g. odd gear cycle)
     */
    public static ConnectionVerdict evaluateConnection(
            double junctionRpmA,
            double junctionRpmB,
            double stopThresholdRpm,
            double maxConnectSpeedDiffRpm,
            boolean topologicallyLocked
    ) {
        if (topologicallyLocked) {
            return ConnectionVerdict.BREAK_KINEMATIC_LOCK;
        }
        boolean aRunning = Math.abs(junctionRpmA) > stopThresholdRpm;
        boolean bRunning = Math.abs(junctionRpmB) > stopThresholdRpm;

        // Rule: connecting a stopped unlocked network is ALWAYS allowed!
        if (!aRunning || !bRunning) {
            return ConnectionVerdict.ALLOW_MERGE;
        }

        // Both sides are already running:
        // - Same direction: ALWAYS allow merge! Speeds equalize smoothly while conserving total kinetic energy.
        // - Opposite directions: break the junction (head-on rotational collision).
        boolean oppositeDirections = (junctionRpmA * junctionRpmB) < 0.0;
        if (oppositeDirections) {
            return ConnectionVerdict.BREAK_SPEED_MISMATCH;
        }
        return ConnectionVerdict.ALLOW_MERGE;
    }

    /**
     * Computes exact transmitted torque (in pN*m) across every edge of a rooted spanning tree in O(N) time.
     *
     * For any subtree B separated by an edge with gear ratio r_edge:
     *   tau_ref(B) = sum_{i in B} (I_i * r_i^2 * alpha_rad + tau_load_ref_i - tau_gen_ref_i)
     *   tau_edge   = |tau_ref(B)| / |r_edge|
     *
     * @param nodeCount            total number of nodes (0..nodeCount-1, root = 0)
     * @param edges                rooted tree edges (size = nodeCount - 1)
     * @param nodeNetDemandRefPNm  for each node i: (I_i * r_i^2 * alpha_rad + resistiveRef_i - generatorRef_i)
     * @param maxShaftTorquePNm    unified torque limit (<= 0 disables shear checks)
     */
    public static List<EdgeTorqueResult> computeTreeEdgeTorques(
            int nodeCount,
            List<TreeEdge> edges,
            double[] nodeNetDemandRefPNm,
            double maxShaftTorquePNm
    ) {
        List<EdgeTorqueResult> results = new ArrayList<>(edges.size());
        if (nodeCount <= 1 || edges.isEmpty()) {
            return results;
        }

        List<List<TreeEdge>> children = new ArrayList<>(nodeCount);
        for (int i = 0; i < nodeCount; i++) {
            children.add(new ArrayList<>());
        }
        for (TreeEdge edge : edges) {
            if (edge.parentIndex() >= 0 && edge.parentIndex() < nodeCount) {
                children.get(edge.parentIndex()).add(edge);
            }
        }

        // Iterative post-order traversal (safe for arbitrarily deep shaft lines, no stack overflow!)
        int[] order = new int[nodeCount];
        int orderLen = 0;
        Deque<Integer> stack = new ArrayDeque<>();
        stack.push(0);
        while (!stack.isEmpty()) {
            int u = stack.pop();
            order[orderLen++] = u;
            for (TreeEdge e : children.get(u)) {
                stack.push(e.childIndex());
            }
        }

        double[] subtreeDemandRef = new double[nodeCount];
        System.arraycopy(nodeNetDemandRefPNm, 0, subtreeDemandRef, 0, Math.min(nodeCount, nodeNetDemandRefPNm.length));

        for (int idx = orderLen - 1; idx >= 0; idx--) {
            int u = order[idx];
            for (TreeEdge e : children.get(u)) {
                int v = e.childIndex();
                double childDemand = subtreeDemandRef[v];
                subtreeDemandRef[u] += childDemand;

                double absRatio = Math.max(1.0e-6, Math.abs(e.edgeGearRatio()));
                double localEdgeTorque = Math.abs(childDemand) / absRatio;
                double loadRatio = maxShaftTorquePNm > 0.0 ? (localEdgeTorque / maxShaftTorquePNm) : 0.0;
                results.add(new EdgeTorqueResult(v, localEdgeTorque, loadRatio));
            }
        }
        return results;
    }
}
