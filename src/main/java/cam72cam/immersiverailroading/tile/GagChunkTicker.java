package cam72cam.immersiverailroading.tile;

import cam72cam.immersiverailroading.Config.ConfigBalance;
import cam72cam.immersiverailroading.IRBlocks;
import cam72cam.immersiverailroading.thirdparty.trackapi.TileEntityTickableTrack;
import cam72cam.mod.ModCore;
import cam72cam.mod.resource.Identifier;
import net.minecraft.CrashReport;
import net.minecraft.ReportedException;
import net.minecraft.core.BlockPos;
import net.minecraft.server.level.FullChunkStatus;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.world.level.ChunkPos;
import net.minecraft.world.level.block.entity.TickingBlockEntity;
import net.minecraft.world.level.chunk.LevelChunk;
import net.neoforged.neoforge.common.NeoForgeConfig;
import net.neoforged.neoforge.server.timings.TimeTracker;

import java.lang.ref.WeakReference;
import java.util.HashMap;
import java.util.Map;
import java.util.WeakHashMap;

/** One vanilla ticker per occupied chunk. The level owns it; the lookup index must not retain worlds. */
final class GagChunkTicker extends GagWheel implements TickingBlockEntity {
    private static final Map<ServerLevel, Map<Long, WeakReference<GagChunkTicker>>> INDEX = new WeakHashMap<>();
    private final ServerLevel level;
    private final BlockPos anchor, far;
    private final long key;
    private LevelChunk current;

    // Retain the registered type, serialization, capabilities and TrackAPI of the original wrapper.
    static final class GagTile extends TileEntityTickableTrack {
        GagTile(Identifier id) { super(id); }

        @Override
        public void onLoad() {
            super.onLoad();
            // UMC also calls onLoad for historical records reconstituted with an AIR state.
            if (isRemoved() || !(getLevel() instanceof ServerLevel level)
                    || !getBlockState().is(IRBlocks.BLOCK_RAIL_GAG.internal)
                    || !(instance() instanceof TileRailGag gag)) return;
            if (gag.node == null) gag.node = new Node(gag);
            attach(level, getBlockPos(), gag.node);
        }

        private void detach() {
            if (instance() instanceof TileRailGag gag && gag.node != null) gag.node.detach();
        }

        @Override public void setRemoved() { detach(); super.setRemoved(); }
        @Override public void onChunkUnloaded() { detach(); super.onChunkUnloaded(); }
    }

    private GagChunkTicker(ServerLevel level, BlockPos pos) {
        this.level = level;
        key = ChunkPos.asLong(pos);
        anchor = new BlockPos(pos.getX() & ~15, pos.getY(), pos.getZ() & ~15);
        far = anchor.offset(15, 0, 15);
    }

    private static void attach(ServerLevel level, BlockPos pos, Node node) {
        long key = ChunkPos.asLong(pos);
        var map = INDEX.computeIfAbsent(level, ignored -> new HashMap<>());
        var ref = map.get(key);
        var ticker = ref == null ? null : ref.get();
        if (ticker == null) {
            ticker = new GagChunkTicker(level, pos);
            map.put(key, new WeakReference<>(ticker));
            ticker.add(node);
            level.addBlockEntityTicker(ticker);
        } else {
            ticker.add(node);
        }
    }

    @Override public BlockPos getPos() { return anchor; }
    @Override public String getType() { return "immersiverailroading:gag_chunk"; }

    @Override
    public boolean isRemoved() {
        if (!empty()) return false;
        var map = INDEX.get(level);
        if (map != null) {
            var ref = map.get(key);
            if (ref != null && ref.get() == this) map.remove(key);
            if (map.isEmpty()) INDEX.remove(level);
        }
        return true;
    }

    @Override
    public void tick() {
        // Level already checked runsNormally and shouldTickBlocksAt. Never request a missing chunk.
        var chunk = level.getChunkSource().getChunkNow(anchor.getX() >> 4, anchor.getZ() >> 4);
        if (chunk == null || !chunk.getFullStatus().isOrAfter(FullChunkStatus.BLOCK_TICKING)
                || !level.areEntitiesLoaded(key)) return;
        current = chunk;
        try {
            var border = level.getWorldBorder();
            step(ConfigBalance.snowAccumulateRate, ConfigBalance.snowMeltRate != 0,
                    !border.isWithinBounds(anchor) || !border.isWithinBounds(far));
        } finally {
            current = null;
        }
    }

    @Override
    protected boolean inside(Job job) {
        return level.getWorldBorder().isWithinBounds(((TileRailGag) job).internal.getBlockPos());
    }

    @Override
    protected boolean live(Job job) {
        var tile = ((TileRailGag) job).internal;
        var pos = tile.getBlockPos();
        return !tile.isRemoved() && tile.getLevel() == level && current.getBlockEntities().get(pos) == tile
                && current.getBlockState(pos).is(IRBlocks.BLOCK_RAIL_GAG.internal);
    }

    @Override
    protected void dispatch(Job job, int age, boolean snow) {
        var tile = ((TileRailGag) job).internal;
        TimeTracker.BLOCK_ENTITY_UPDATE.trackStart(tile);
        try {
            job.runAt(age, snow);
        } catch (Throwable error) {
            var report = CrashReport.forThrowable(error, "Ticking rail gag");
            tile.fillCrashReportCategory(report.addCategory("Block entity being ticked"));
            if (!NeoForgeConfig.SERVER.removeErroringBlockEntities.get()) throw new ReportedException(report);
            ModCore.catching(error, "Rail gag tick failed at %s", tile.getBlockPos());
            if (current.getBlockEntities().get(tile.getBlockPos()) == tile) current.removeBlockEntity(tile.getBlockPos());
        } finally {
            TimeTracker.BLOCK_ENTITY_UPDATE.trackEnd(tile);
        }
    }

    static boolean confirmMissingOwner(TileRailBase rail) {
        var pos = rail.getParentWithoutDamage();
        if (pos == null || !(rail.internal.getLevel() instanceof ServerLevel level)) return false;
        var chunk = level.getChunkSource().getChunkNow(pos.x >> 4, pos.z >> 4);
        return chunk != null && chunk.getFullStatus().isOrAfter(FullChunkStatus.FULL)
                && level.areEntitiesLoaded(ChunkPos.asLong(pos.internal()))
                && !chunk.getBlockState(pos.internal()).is(IRBlocks.BLOCK_RAIL.internal);
    }
}
