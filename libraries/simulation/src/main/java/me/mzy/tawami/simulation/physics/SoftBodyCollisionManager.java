package me.mzy.tawami.simulation.physics;

import java.util.Arrays;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * 软体碰撞候选管理与分离证书缓存
 * 处理车与车、车自身的碰撞候选缓存
 */
public class SoftBodyCollisionManager {
    public static final int MAX_CONTACTS = 16384;

    // 全局节点最大数量 (供全局节点索引结构按需使用)
    public static final int MAX_GLOBAL_NODES = 32768;

    public final AtomicInteger contactCount = new AtomicInteger(0);
    /** Rare CCD resolutions; retained separately so packed narrow statistics stay compact. */
    public final AtomicInteger sweptResolvedCount = new AtomicInteger(0);

    // --- 接触对缓存 (SoA 风格) ---
    public final SoftBodyVehicle[] contactNodeVeh = new SoftBodyVehicle[MAX_CONTACTS];
    public final int[] contactNodeId = new int[MAX_CONTACTS];
    public final SoftBodyVehicle[] contactTriVeh = new SoftBodyVehicle[MAX_CONTACTS];
    public final int[] contactTriA = new int[MAX_CONTACTS];
    public final int[] contactTriB = new int[MAX_CONTACTS];
    public final int[] contactTriC = new int[MAX_CONTACTS];
    final float[] contactThickness = new float[MAX_CONTACTS];
    /** Side retained only until separation or the next contact-list rebuild. */
    private final byte[] contactSide = new byte[MAX_CONTACTS];
    private final long[] sideNodeResetRevision = new long[MAX_CONTACTS];
    private final long[] sideTriResetRevision = new long[MAX_CONTACTS];

    // A separation certificate is expressed in triangle-A-relative coordinates.
    // Common translation therefore costs nothing, while deformation, acceleration,
    // and direction changes consume the recorded clearance using actual positions.
    private final float[] separationSlack = new float[MAX_CONTACTS];
    private final float[] separationRefPax = new float[MAX_CONTACTS];
    private final float[] separationRefPay = new float[MAX_CONTACTS];
    private final float[] separationRefPaz = new float[MAX_CONTACTS];
    private final float[] separationRefBax = new float[MAX_CONTACTS];
    private final float[] separationRefBay = new float[MAX_CONTACTS];
    private final float[] separationRefBaz = new float[MAX_CONTACTS];
    private final float[] separationRefCax = new float[MAX_CONTACTS];
    private final float[] separationRefCay = new float[MAX_CONTACTS];
    private final float[] separationRefCaz = new float[MAX_CONTACTS];

    public SoftBodyCollisionManager() {
        Arrays.fill(contactThickness, CollisionPipeline.SOFT_CONTACT_THICKNESS);
    }

    final EdgeContacts edges = new EdgeContacts();

    public void clearContacts() {
        edges.clear();
        contactCount.set(0);
    }

    /** Clears contact count and releases retained vehicle references when resetting a world. */
    void clearAndReleaseReferences() {
        clearContacts();
        Arrays.fill(contactNodeVeh, null);
        Arrays.fill(contactTriVeh, null);
    }

    public boolean addContact(SoftBodyVehicle nodeVeh, int nodeId, SoftBodyVehicle triVeh, int nA, int nB, int nC) {
        return addContact(nodeVeh, nodeId, triVeh, nA, nB, nC, CollisionPipeline.SOFT_CONTACT_THICKNESS);
    }

    boolean addContact(SoftBodyVehicle nodeVeh, int nodeId, SoftBodyVehicle triVeh,
                       int nA, int nB, int nC, float thickness) {
        // 多线程通过一条原子指令抢占数组索引，无锁等待
        int idx = contactCount.getAndIncrement();

        if (idx >= MAX_CONTACTS) {
            contactCount.decrementAndGet(); // 已满则回退
            return false;
        }

        contactNodeVeh[idx] = nodeVeh;
        contactNodeId[idx] = nodeId;
        contactTriVeh[idx] = triVeh;
        contactTriA[idx] = nA;
        contactTriB[idx] = nB;
        contactTriC[idx] = nC;
        contactThickness[idx] = thickness;
        contactSide[idx] = 0;
        separationSlack[idx] = 0.0f;
        return true;
    }

    /** Appends one completed task buffer without per-contact atomic operations. */
    int appendContacts(CollisionCandidateBuffer source) {
        int base = contactCount.get();
        int stored = Math.min(source.count, MAX_CONTACTS - base);
        if (stored <= 0) return 0;

        System.arraycopy(source.nodeVehicles, 0, contactNodeVeh, base, stored);
        System.arraycopy(source.nodeIds, 0, contactNodeId, base, stored);
        System.arraycopy(source.triangleVehicles, 0, contactTriVeh, base, stored);
        System.arraycopy(source.triangleA, 0, contactTriA, base, stored);
        System.arraycopy(source.triangleB, 0, contactTriB, base, stored);
        System.arraycopy(source.triangleC, 0, contactTriC, base, stored);
        System.arraycopy(source.thicknesses, 0, contactThickness, base, stored);
        Arrays.fill(contactSide, base, base + stored, (byte) 0);
        Arrays.fill(separationSlack, base, base + stored, 0.0f);
        contactCount.set(base + stored);
        return stored;
    }

    boolean separationCertificateStillValid(int contactId,
                                            float pax, float pay, float paz,
                                            float bax, float bay, float baz,
                                            float cax, float cay, float caz) {
        float slack = separationSlack[contactId];
        if (!(slack > 0.0f)) return false;

        // L1 distances are cheap upper bounds on Euclidean movement. Expressing
        // all three vectors relative to A makes rigid translation cancel exactly.
        float pointMovement = Math.abs(pax - separationRefPax[contactId])
                + Math.abs(pay - separationRefPay[contactId])
                + Math.abs(paz - separationRefPaz[contactId]);
        float bMovement = Math.abs(bax - separationRefBax[contactId])
                + Math.abs(bay - separationRefBay[contactId])
                + Math.abs(baz - separationRefBaz[contactId]);
        float cMovement = Math.abs(cax - separationRefCax[contactId])
                + Math.abs(cay - separationRefCay[contactId])
                + Math.abs(caz - separationRefCaz[contactId]);
        return pointMovement + Math.max(bMovement, cMovement) < slack;
    }

    void recordSeparationCertificate(int contactId, float slack,
                                     float pax, float pay, float paz,
                                     float bax, float bay, float baz,
                                     float cax, float cay, float caz) {
        // Narrow phase rejected this contact; a later approach chooses its side anew.
        contactSide[contactId] = 0;
        if (!(slack > 0.0f) || !Float.isFinite(slack)) {
            separationSlack[contactId] = 0.0f;
            return;
        }
        separationRefPax[contactId] = pax;
        separationRefPay[contactId] = pay;
        separationRefPaz[contactId] = paz;
        separationRefBax[contactId] = bax;
        separationRefBay[contactId] = bay;
        separationRefBaz[contactId] = baz;
        separationRefCax[contactId] = cax;
        separationRefCay[contactId] = cay;
        separationRefCaz[contactId] = caz;
        separationSlack[contactId] = slack;
    }

    void invalidateSeparationCertificate(int contactId) {
        separationSlack[contactId] = 0.0f;
    }

    /** An ineligible contact must choose its side anew if it becomes eligible again. */
    void clearContactState(int contactId) {
        contactSide[contactId] = 0;
        separationSlack[contactId] = 0.0f;
    }

    float contactSide(int contactId) {
        if (contactSide[contactId] != 0
                && (sideNodeResetRevision[contactId] != contactNodeVeh[contactId].collisionResetRevision
                || sideTriResetRevision[contactId] != contactTriVeh[contactId].collisionResetRevision)) {
            contactSide[contactId] = 0;
        }
        return contactSide[contactId];
    }

    void rememberContactSide(int contactId, float side) {
        contactSide[contactId] = side >= 0.0f ? (byte) 1 : (byte) -1;
        sideNodeResetRevision[contactId] = contactNodeVeh[contactId].collisionResetRevision;
        sideTriResetRevision[contactId] = contactTriVeh[contactId].collisionResetRevision;
    }
}
