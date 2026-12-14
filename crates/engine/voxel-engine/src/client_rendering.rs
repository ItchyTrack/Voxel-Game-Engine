use bevy::app::{PluginGroup, PluginGroupBuilder};
use voxel_marching_renderer::{VoxelMarchingRendererPlugin, VoxelMarchingTilesPlugin};
use voxel_raster_renderer::{VoxelRasterRendererPlugin, VoxelRasterTilesPlugin};
use voxel_ray_renderer::{VoxelRayRendererPlugin, VoxelRayTilesPlugin};

use crate::camera_tiles::{CameraTiles, CameraTilesPlugin};

#[derive(Default)]
pub struct ClientRenderingPlugins;

impl PluginGroup for ClientRenderingPlugins {
	fn build(self) -> PluginGroupBuilder {
		PluginGroupBuilder::start::<Self>()
			.add(VoxelRayRendererPlugin)
			.add(VoxelRayTilesPlugin::<CameraTiles>::default())
			.add(VoxelRasterRendererPlugin)
			.add(VoxelRasterTilesPlugin::<CameraTiles>::default())
			.add(VoxelMarchingRendererPlugin)
			.add(VoxelMarchingTilesPlugin::<CameraTiles>::default())
			.add(CameraTilesPlugin)
	}
}
