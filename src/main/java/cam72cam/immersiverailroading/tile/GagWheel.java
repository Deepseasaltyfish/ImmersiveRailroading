package cam72cam.immersiverailroading.tile;

import java.util.concurrent.ThreadLocalRandom;

/** One server thread, one clock per eligible chunk. No Minecraft dependencies. */
abstract class GagWheel {
    public interface Job {
        int storedAge();
        void storeAge(int value);
        boolean active();
        boolean dirty();
        int missingBedPhase(); // -1 if already resolved
        void runAt(int age, boolean snow);
    }

    // One intrusive link pair for the due slot and one for the membership list.
    // No per-tick snapshot, no search when replacing an entity during a callback.
    public static final class Node {
        private final Job job;
        private GagWheel wheel;
        private Node prev, next, older, newer;
        private long base, due, snow;
        private boolean enabled;
        public Node(Job job) { this.job = job; }
        public int age() { return wheel == null || !enabled ? job.storedAge() : (int)(wheel.now - base); }
        public void wake() {
            if (wheel != null && enabled && due > wheel.now + 1) {
                wheel.unlink(this);
                wheel.insert(this, wheel.now + 1);
            }
        }
        public void detach() { if (wheel != null) wheel.remove(this); }
        public boolean attached() { return wheel != null; }
    }
    private final Node[] slots = new Node[512];
    private Node first;
    private long now;
    private int rate;
    private boolean melt, partial, ready;
    protected abstract boolean live(Job j);
    protected abstract boolean inside(Job j);
    protected void dispatch(Job job, int age, boolean snow) {
        job.runAt(age, snow);
    }

    // Geometric waiting time for the original 1 / (rate * 10) weather check.
    protected int snowDelay(int value) {
        if (value <= 0) return Integer.MAX_VALUE;
        double wait = Math.log1p(-ThreadLocalRandom.current().nextDouble()) / Math.log1p(-0.1 / value);
        return (int)Math.min(Integer.MAX_VALUE, 1 + Math.floor(wait));
    }
    private long snowAt() { return rate > 0 ? now + snowDelay(rate) : Long.MAX_VALUE; }
    public final boolean empty() { return first == null; }
    public final void add(Node n) {
        if (n.wheel == this) return;
        n.detach(); n.wheel = this;
        n.newer = first;
        if (first != null) first.older = n;
        first = n;
        if (ready && (!partial || inside(n.job))) enable(n);
    }
    private void enable(Node n) {
        n.enabled = true; n.base = now - n.job.storedAge(); n.snow = snowAt(); plan(n);
    }
    private void pause(Node n) {
        n.job.storeAge(n.age()); unlink(n); n.enabled = false;
    }
    private void remove(Node n) {
        pause(n);
        if (n.older != null) n.older.newer = n.newer; else first = n.newer;
        if (n.newer != null) n.newer.older = n.older;
        n.older = n.newer = null; n.wheel = null;
    }
    private void unlink(Node n) {
        if (n.due == 0) return;
        if (n.prev == null) slots[(int)n.due & 511] = n.next; else n.prev.next = n.next;
        if (n.next != null) n.next.prev = n.prev;
        n.due = 0; n.next = n.prev = null;
    }
    private void insert(Node n, long when) {
        assert when > now && when <= now + 500 && n.due == 0;
        int i = (int)when & 511;
        n.due = when; n.next = slots[i]; slots[i] = n;
        if (n.next != null) n.next.prev = n;
    }
    private void plan(Node n) {
        Job j = n.job;
        int age = n.age();
        int delay = age < 500 ? 500 - age : 100 - age % 100;
        if (j.active() || melt || age < 0 || age == Integer.MAX_VALUE) delay = 1;
        if (j.dirty() && age >= 0) delay = Math.min(delay, age < 6 ? 6 - age : 1);
        int phase = j.missingBedPhase();
        if (phase >= 0) delay = Math.min(delay, 1 + Math.floorMod(phase - 1 - age % 20, 20));
        // An int age can wrap on extremely long lived chunks. Do not skip the wrap.
        if (age >= 0) delay = (int)Math.min(delay, 1L + Integer.MAX_VALUE - age);
        insert(n, Math.min(now + delay, n.snow));
    }
    // Call only in the real BE phase, and only when the chunk is eligible.
    public final void step(int newRate, boolean newMelt, boolean edge) {
        boolean config = rate != newRate || melt != newMelt;
        rate = newRate; melt = newMelt;
        // Normally O(1) plus due work. Only edge chunks need individual border checks.
        if (!ready || config || edge || partial) {
            for (Node n = first, next; n != null; n = next) {
                next = n.newer;
                if (!live(n.job)) { remove(n); continue; }
                boolean on = !edge || inside(n.job);
                if (n.enabled && (!on || config)) pause(n);
                if (!n.enabled && on) enable(n);
            }
            ready = true; partial = edge;
        }
        int slot = (int)++now & 511;
        Node n;
        // Re-read the slot head: a callback can detach its successor or the whole bucket.
        while ((n = slots[slot]) != null) {
            assert n.due == now;
            unlink(n);
            if (!live(n.job)) { remove(n); continue; }
            boolean flake = n.snow == now;
            if (flake) n.snow = snowAt();
            try { dispatch(n.job, n.age(), flake); }
            finally { if (n.wheel == this && n.enabled && n.due == 0) plan(n); }
        }
    }
}
