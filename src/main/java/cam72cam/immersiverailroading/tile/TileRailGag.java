package cam72cam.immersiverailroading.tile;

import cam72cam.mod.block.tile.TileEntity;
import cam72cam.mod.resource.Identifier;

public class TileRailGag extends TileRailBase implements GagWheel.Job {
	// Read once: changing the strategy while a level is loaded would lose or duplicate tickers.
	public static final boolean CHUNK_TICKING = Boolean.getBoolean("ir.gagScheduler");
	GagWheel.Node node; // Server-only, allocated on real chunk load; never serialized.

	@Override
	public TileEntity supplier(Identifier id) {
		return CHUNK_TICKING ? new GagChunkTicker.GagTile(id) : super.supplier(id);
	}

	@Override
	public int getTicksExisted() {
		return node == null ? super.getTicksExisted() : node.age();
	}

	@Override
	void wakeGag() {
		if (node != null) node.wake();
	}

	@Override public int storedAge() { return super.getTicksExisted(); }
	@Override public void storeAge(int age) { storeTicks(age); }
	@Override public boolean active() { return getAugment() != null; }
	@Override public boolean dirty() { return blockUpdate; }
	@Override public int missingBedPhase() { return railBedCache == null ? Math.floorMod(getPos().hashCode(), 20) : -1; }
	@Override public void runAt(int age, boolean snow) { tickAt(age, true, snow); }

	public void setFlexible(boolean flexible) {
		this.flexible = flexible;
	}

	public double getRenderDistance() {
		return 0;
	}
}
