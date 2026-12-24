package cam72cam.immersiverailroading.track.graph;

import cam72cam.immersiverailroading.library.Gauge;
import cam72cam.immersiverailroading.library.SwitchState;
import cam72cam.mod.math.Vec3i;
import java.util.List;
import java.util.function.Supplier;
import static cam72cam.immersiverailroading.track.graph.TrackEdge.EdgeType.*;

/** Run the production hub selector with real node IDs, without creating a Minecraft level. */
public final class HubCheck {
    private static TrackNodeId node(int path, int sample) {
        return new TrackNodeId(0, new Vec3i(0, 0, 0), path, Gauge.standard(), sample);
    }

    public static void run() {
        var hub = node(0, 0);
        var main = new TrackEdge(hub, node(0, 30), NORMAL);
        var first = new TrackEdge(hub, node(1, 0), GAP);
        var second = new TrackEdge(hub, node(2, 0), GAP);
        var outside = new TrackNodeId(0, new Vec3i(1, 0, 0), 0, Gauge.standard(), 12);
        var entry = new TrackEdge(outside, hub, GAP);
        var exit = new TrackEdge(hub, outside, GAP);
        var info = new TrackTopology.SwitchInfo(main.to, List.of(first.to, second.to), hub.regionBlockPos());
        var choices = List.of(second, main, first, exit);
        for (var state : SwitchState.values()) {
            var target = switch (state) {
                case NONE, STRAIGHT -> main;
                case TURN -> first;
                case TURN_BRANCH2 -> second;
                default -> null;
            };
            for (var incoming : List.of(entry, exit)) {
                if (OffWorldMovementTrack.pickFromHub(incoming, hub, info, choices, () -> state) != target)
                    throw new AssertionError("facing switch " + state.name());
            }
        }
        Supplier<SwitchState> trailing = () -> { throw new AssertionError("trailing move reselected a branch"); };
        for (var incoming : List.of(main, new TrackEdge(node(0, 10), hub, NORMAL), first, new TrackEdge(second.to, hub, GAP))) {
            if (OffWorldMovementTrack.pickFromHub(incoming, hub, info, choices, trailing) != exit
                    || OffWorldMovementTrack.pickFromHub(incoming, hub, info, List.of(main, first, second), trailing) != null)
                throw new AssertionError("trailing switch exit");
        }
        System.out.println("IR facing/trailing, split main, missing branch and disconnected hub checks passed");
    }
}
