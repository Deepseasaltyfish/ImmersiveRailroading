package cam72cam.immersiverailroading.thirdparty.sable;

import cam72cam.mod.math.Vec3i;
import cam72cam.mod.serialization.TagCompound;
import dev.ryanhcode.sable.api.SubLevelAssemblyHelper.AssemblyTransform;
import dev.ryanhcode.sable.companion.math.Pose3d;
import net.minecraft.core.BlockPos;
import net.minecraft.nbt.CompoundTag;
import net.minecraft.world.level.ChunkPos;
import net.minecraft.world.phys.Vec3;

import java.util.List;

public final class StockCheck {
    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }

    public static void run() {
        // Reproduce a mixed UMC keep-loaded file: terrain, two old plot anchors, malformed row.
        String terrain = Long.toString(ChunkPos.asLong(21, -2));
        var saved = List.of(terrain, Long.toString(ChunkPos.asLong(1280064, 1281600)),
                "  " + ChunkPos.asLong(1280064, 1282240), "bad");
        var restored = PlotTickets.terrainOnly(saved, pos -> pos.x == 1280064 && (pos.z == 1281600 || pos.z == 1282240));
        check(restored.equals(List.of(terrain, "bad")), "restored a plot ticket or removed a terrain entry");
        check(PlotTickets.terrainOnly(saved, pos -> false).equals(saved), "terrain-only list changed");
        check(PlotTickets.terrainOnly(saved.subList(1, 3), pos -> true).isEmpty(), "plot-only list not empty");

        Vec3 stock = new Vec3(20481028.6, 128.4, 20505607.5);
        Vec3 player = new Vec3(96, -60, -27);
        var pose = new Pose3d();
        pose.rotationPoint().set(20481032, 128, 20505608);
        pose.position().set(player.x, player.y, player.z);
        pose.orientation().rotationYXZ(1.2, -.5, .3);
        check(StockVisibility.project(null, stock) == stock, "terrain must not move");
        check(player.distanceToSqr(stock) > 288 * 288, "unprojected vehicle would be pooled");
        Vec3 visible = StockVisibility.project(pose, stock);
        check(player.distanceToSqr(visible) < 256 * 256, "nearby offline plot vehicle must wake");
        check(pose.transformPositionInverse(visible).distanceToSqr(stock) < 1e-12, "position round trip");
        Vec3 eye = new Vec3(0, 1.62, 0);
        Vec3 local = stock.add(1.1, 0.8, -2.7);
        for (int i = 0; i < 360; i++) {
            pose.orientation().rotationYXZ(Math.toRadians(i), .3 * Math.sin(i), .2 * Math.cos(i));
            pose.position().set(player.x + i * .1, player.y, player.z - i * .03);
            Vec3 feet = StockRiding.worldFeet(pose, local, eye, player);
            check(feet.distanceToSqr(player) < 64 * 64, "passenger sent to plot");
            check(feet.add(eye).distanceToSqr(pose.transformPosition(local.add(eye))) < 1e-12, "rider pivot");
            check(StockRiding.localFeet(pose, feet, eye).distanceToSqr(local) < 1e-12, "boarding round trip");
        }
        check(StockRiding.worldFeet(null, local, eye, player) == player, "unloaded plot moved passenger");
        pose.position().add(350, 0, 0);
        check(player.distanceToSqr(StockVisibility.project(pose, stock)) > 288 * 288, "far platform must still sleep");

        var anchor = new BlockPos(-25, -60, 19);
        var plot = new BlockPos(20481032, 128, 20505608);
        var toPlot = new AssemblyTransform(anchor, plot, 0, null, null);
        var toGround = new AssemblyTransform(plot, anchor, 0, null, null);
        for (int n : new int[] {1, 3}) {
            var data = new TagCompound();
            var points = new TagCompound();
            points.setInteger("amount", n);
            for (int i = 0; i < n; i++) points.setVec3i("" + i, new Vec3i(anchor.offset(1 + i, i, -4)));
            data.set("subInfoPos", points);
            data.setVec3i("parent", new Vec3i(0, -1, 0));
            var tag = new CompoundTag();
            tag.put("instanceData", data.internal);
            var before = tag.copy();
            SwitchRelocation.moveBranches(tag, toPlot::apply);
            for (int i = 0; i < n; i++) {
                var branch = data.get("subInfoPos").getVec3i("" + i);
                check(branch.equals(new Vec3i(plot.offset(1 + i, i, -4))), "wrong relocated switch branch");
            }
            check(data.getVec3i("parent").equals(new Vec3i(0, -1, 0)), "relative parent changed");
            SwitchRelocation.moveBranches(tag, toGround::apply);
            check(before.equals(tag), "switch round trip changed unrelated NBT");
        }
        var broken = new CompoundTag();
        var list = new TagCompound();
        list.setInteger("amount", 2);
        list.setVec3i("0", new Vec3i(anchor));
        list.setInteger("1", 123);
        broken.put("subInfoPos", list.internal);
        var original = broken.copy();
        SwitchRelocation.moveBranches(broken, toPlot::apply);
        check(broken.equals(original), "partial rewrite of malformed switch");
        System.out.println("UMC ticket restore, IR stock proximity, 360 riding poses, moving platform, switch and multiswitch NBT round trips passed");
    }
}
