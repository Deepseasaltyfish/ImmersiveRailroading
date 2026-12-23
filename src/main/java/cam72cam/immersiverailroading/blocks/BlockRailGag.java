package cam72cam.immersiverailroading.blocks;

import cam72cam.immersiverailroading.tile.TileRailGag;
import cam72cam.mod.block.BlockEntity;
import cam72cam.mod.block.tile.TileEntity;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.entity.BlockEntityTicker;
import net.minecraft.world.level.block.entity.BlockEntityType;
import net.minecraft.world.level.block.state.BlockState;

public class BlockRailGag extends BlockRailBase {
	public BlockRailGag() {
		super("block_rail_gag");
	}

	@Override
	protected boolean ticksOnClient() {
		return false;
	}

	@Override
	protected BlockInternal getBlock() {
		if (!TileRailGag.CHUNK_TICKING) return super.getBlock();
		return new BlockTypeInternal() {
			@Override
			public <T extends net.minecraft.world.level.block.entity.BlockEntity> BlockEntityTicker<T> getTicker(
					Level level, BlockState state, BlockEntityType<T> type) {
				// Only this exact pair uses the chunk clock. Preserve the fallback for legacy mismatches.
				if (level instanceof ServerLevel && state.is(this) && type == TileEntity.getType(BlockRailGag.this.id)) {
					return null;
				}
				return super.getTicker(level, state, type);
			}
		};
	}

	@Override
	public BlockEntity constructBlockEntity() {
		return new TileRailGag();
	}
}
