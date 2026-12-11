package cam72cam.immersiverailroading.render.rail;

import cam72cam.immersiverailroading.model.TrackModel;
import cam72cam.immersiverailroading.registry.DefinitionManager;
import cam72cam.immersiverailroading.track.VecYPR;
import cam72cam.immersiverailroading.util.RailInfo;
import cam72cam.mod.MinecraftClient;
import cam72cam.mod.math.Vec3d;
import cam72cam.mod.model.common.mesh.ModelSetBuilder;
import cam72cam.mod.render.opengl.RenderState;
import cam72cam.mod.render.opengl.VBO;
import cam72cam.mod.util.collection.ExpireableMap;
import util.Matrix4;

import java.util.List;

public class RailBuilderRender {
    private record ModelKey(TrackModel track, String key) {}
    private static final ExpireableMap<ModelKey, Geometry> cache = new ExpireableMap<>((k, v) -> {
        if (v.vbo != null) {
            v.vbo.dispose();
            v.vbo = null;
        }
    });

    static final class Geometry {
        final TrackModel track;
        private final List<TrackModel.Part> parts;
        private VBO vbo;

        Geometry(TrackModel track, List<TrackModel.Part> parts) {
            this.track = track;
            this.parts = parts;
        }

        void append(ModelSetBuilder builder, Vec3d offset) {
            for (TrackModel.Part part : parts) {
                Matrix4 transform = part.transform();
                if (offset != null) {
                    transform = new Matrix4().translate(offset.x, offset.y, offset.z).multiply(transform);
                }
                builder.append(part.groups(), transform);
            }
        }

        boolean draw(RenderState state, boolean waitForLoad) {
            if (vbo == null) {
                ModelSetBuilder builder = ModelSetBuilder.of(track.model);
                append(builder, null);
                vbo = builder.buildVBO();
            }
            try (VBO.Binding binding = vbo.bind(state, waitForLoad)) {
                binding.draw();
                return binding.isLoaded();
            }
        }
    }

    public static void renderRailBuilder(RailInfo info, List<VecYPR> renderData, RenderState state) {
        renderRailBuilder(info, renderData, info.uniqueID, state);
    }

    static void renderRailBuilder(RailInfo info, List<VecYPR> renderData, String modelKey, RenderState state) {
        Geometry geometry = getGeometry(info, renderData, modelKey);
        if (geometry == null) {
            return;
        }

        MinecraftClient.startProfiler("irTrackModel");
        geometry.draw(state, info.settings.type.isTable());
        MinecraftClient.endProfiler();
    }

    static Geometry getGeometry(RailInfo info, List<VecYPR> renderData, String modelKey) {
        TrackModel track = DefinitionManager.getTrack(info.settings.track, info.settings.gauge.value());
        if (track == null) {
            return null;
        }

        ModelKey key = new ModelKey(track, modelKey);
        Geometry cached = cache.get(key);
        if (cached == null) {
            cached = new Geometry(track, track.getParts(info, renderData));
            cache.put(key, cached);
        }
        return cached;
    }
}
