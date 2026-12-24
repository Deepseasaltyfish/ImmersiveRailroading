package cam72cam.immersiverailroading.thirdparty.simurail;

import cam72cam.immersiverailroading.library.Gauge;
import cam72cam.immersiverailroading.track.VecYPR;
import cam72cam.immersiverailroading.track.graph.*;
import cam72cam.mod.math.Vec3i;
import cam72cam.mod.math.Vec3d;
import com.crystaelix.simurail.api.math.Basis3d;
import com.crystaelix.simurail.content.track.StraightTrackSegment;
import java.util.List;
import org.joml.Vector3d;

/** Standalone compile and orientation check; does not initialize a Minecraft level. */
public final class SimurailFrameCheck {
    private static Vector3d vector(Vec3d point) {
        return new Vector3d(point.x, point.y, point.z);
    }

    private static void check(boolean condition, String hint) {
        if (!condition) throw new AssertionError(hint);
    }

    private static void checkContact() {
        var offset = new Vec3d(-512.044, 70.125, 511.999);
        var a = new VecYPR(0, 0, 0, 37, -9, 6);
        var dir = vector(a.toMatrix3().forward());
        var b = new VecYPR(dir.x * 0.17, dir.y * 0.17, dir.z * 0.17, 37, -9, 14);
        var c = new VecYPR(dir.x * 0.42, dir.y * 0.42, dir.z * 0.42, 37, -9, 14);
        var points = List.of(a, a, b, c);
        var start = vector(offset).add(vector(a)).fma(-0.342578125, vector(a.toMatrix3().up()));
        var end = vector(offset).add(vector(b)).fma(-0.342578125, vector(b.toMatrix3().up()));
        var pos = new Vector3d(start).lerp(end, 0.5);
        dir = new Vector3d(end).sub(start).normalize();
        var up = vector(new VecYPR(0, 0, 0, 37, -9, 10).toMatrix3().up());
        var hit = SampleContact.closest(points, offset, pos, dir, up, false, null);
        check(hit != null && hit.start().distance(start) < 1e-9 && hit.end().distance(end) < 1e-9,
                "sub-half-block chord or negative region offset");
        check(hit.normal().distance(up) < 1e-6, "midpoint roll on grade");
        var reverse = SampleContact.closest(points, offset, pos, new Vector3d(dir).negate(), up, false, null);
        check(reverse != null && reverse.normal().distance(hit.normal()) < 1e-9, "reverse normal");
        var side = dir.cross(up, new Vector3d());
        check(SampleContact.closest(points, offset, pos, side, up, false, null) == null, "perpendicular crossing");
        check(SampleContact.closest(points, offset, new Vector3d(pos).fma(0.51, side), dir, up, false, null) == null,
                "outside lateral range");
        check(SampleContact.closest(points, offset, new Vector3d(start).fma(0.6, dir), dir, up, false, null) == null,
                "past end of track");
        check(SampleContact.closest(List.of(a, a), offset, pos, dir, up, false, null) == null, "degenerate points");
        var next = SampleContact.closest(points, offset, new Vector3d(end).fma(0.1, vector(b.toMatrix3().forward())), dir, up, false, null);
        check(next != null && next.start().distance(hit.end()) < 1e-9, "successive chords");
        var cursor = new RailSpan.Cursor(new RailSpan(null, null, null, points, offset, 0, 3), hit.index());
        var segment = new StraightTrackSegment(new SimurailCompat.SampleLocation(hit.start(), cursor, true),
                new SimurailCompat.SampleLocation(hit.end(), cursor, false), 0, 0, hit.normal(), null);
        check(SimurailCompat.isIR(segment.reverse()) && segment.edgeStart() == segment.reverse().edgeEnd(), "cursor reversal");
        check(segment.start().distance(start) < 1e-9 && segment.reverse().start().distance(hit.end()) < 1e-9,
                "Create node quantization");
        check(segment.reverse().basis().vertical().distance(up) < 1e-6, "SimuRail reversal");
        System.out.println("IR sampled chord / SimuRail segment checks passed");
    }

    private static RailSpan span(TrackEdge.EdgeType type, int first, int last, double... z) {
        var points = java.util.Arrays.stream(z).mapToObj(v -> new VecYPR(0, 0.342578125, v, 0, 0, 0)).toList();
        var block = new Vec3i(0, 0, 0);
        var edge = new TrackEdge(new TrackNodeId(0, block, 0, Gauge.standard(), first),
                new TrackNodeId(0, block, 0, Gauge.standard(), last), type);
        return new RailSpan(edge, null, null, points, Vec3d.ZERO, first, last);
    }

    private static RailSpan.Match walk(RailSpan span, int index, boolean forward, double x, double z, RailSpan.Next next) {
        return new RailSpan.Cursor(span, index).advance(forward, new Vec3d(0, 0, forward ? 1 : -1),
                new Vector3d(x, 0, z), new Vector3d(0, 0, 1), new Vector3d(0, 1, 0), false, next);
    }

    private static void checkCursor() {
        var line = span(TrackEdge.EdgeType.NORMAL, 0, 4, 0, .25, .25, .5, .75);
        var gap = span(TrackEdge.EdgeType.GAP, 0, 1, .75, 1.25);
        var tie = span(TrackEdge.EdgeType.GAP, 0, 1, 1.25, 1.25);
        var reverse = span(TrackEdge.EdgeType.NORMAL, 2, 0, 1.75, 1.5, 1.25);
        RailSpan.Next noExit = (e, t, h) -> { throw new AssertionError("unexpected edge lookup"); };
        check(walk(line, 0, true, 0, .63, noExit).contact().index() == 3, "skip samples");
        check(walk(line, 3, false, 0, .13, noExit).contact().index() == 0, "backing across repeats");
        check(walk(line, 0, true, .55, .37, noExit) == null, "lateral loss");
        RailSpan.Next route = (e, towardTo, h) -> {
            check(towardTo && h.z > .99, "incoming direction");
            if (e == line.edge()) return gap;
            if (e == gap.edge()) return tie;
            if (e == tie.edge()) return reverse;
            throw new AssertionError("unexpected transition");
        };
        check(walk(line, 3, true, 0, 1, route).span() == gap, "physical GAP");
        var hit = walk(line, 3, true, 0, 1.65, route);
        check(hit.span() == reverse && hit.contact().index() == 0, "GAP + zero tie + reverse span");
        check(walk(reverse, 1, true, 0, 1, (e, t, h) -> {
            check(!t && e == reverse.edge(), "cross from endpoint when backing");
            return gap;
        }).span() == gap, "backing onto gap");
        check(walk(line, 3, true, 0, .9, (e, t, h) -> null) == null, "no connected edge");
        int[] calls = {0};
        check(walk(line, 3, true, 0, 1.5, (e, t, h) -> {
            check(++calls[0] <= 64, "unbounded zero-length loop");
            return tie;
        }) == null, "reject cycle");
        System.out.println("IR sample cursor, reverse travel, physical and zero GAP checks passed");
    }

    public static void main(String[] args) {
        Gauge.register(Gauge.STANDARD, "standard");
        checkContact();
        checkCursor();
        HubCheck.run();
        var monitor = new AxleMonitor();
        check(!monitor.slowing(-8, .01) && monitor.slowing(-.2, .02), "rapid reverse-speed drop");
        check(!monitor.slowing(0, .26) && !monitor.slowing(.1, .01), "expired speed window and rest");
        int count = 0;
        double maxError = 0;
        for (float yaw : new float[]{0, 37, 90, 180, 267, 359}) {
            for (float pitch : new float[]{-12, 0, 9}) {
                for (float roll : new float[]{-15, -5, 0, 5, 15}) {
                    var rotation = new VecYPR(0, 0, 0, yaw, pitch, roll).toMatrix3();
                    var forward = vector(rotation.forward());
                    var up = vector(rotation.up());
                    var a = new Basis3d().orthogonalized(forward, up);
                    var b = new Basis3d().orthogonalized(forward.negate(), up);
                    maxError = Math.max(maxError, Math.max(a.vertical.distance(up), b.vertical.distance(up)));
                    maxError = Math.max(maxError, a.lateral.distance(b.lateral.negate()));
                    if (!(maxError < 1e-6)) {
                        throw new AssertionError("yaw=" + yaw + ", pitch=" + pitch + ", roll=" + roll + ", error=" + maxError);
                    }
                    count++;
                }
            }
        }
        System.out.println("IR / SimuRail orientation pairs=" + count + " maxError=" + maxError);
    }
}
