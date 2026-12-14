mod edit_api;
mod grid_store;
mod voxel_store_source;

pub use edit_api::GridStoreEditApi;
pub use grid_store::GridStore;
pub use voxel_store_source::VoxelStoreSource;

use bevy::prelude::*;
use bile_data::{
	BileDataSchedule, BileDataSystemSet,
	simple::ownership::storage::BileRegisterOwnershipFulfiller,
	streaming::gather::BileRegisterGather,
};
use bile_scene::NodeBoundsParts;
use voxel_mass::{GridMassParts, VoxelMassPlugin, VoxelMassReaders};
use voxel_sources::{ChunkData, VoxelData, VoxelSourcesPlugin};

#[derive(Default)]
pub struct VoxelStoreSourcePlugin;

impl Plugin for VoxelStoreSourcePlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<VoxelSourcesPlugin>() {
			app.add_plugins(VoxelSourcesPlugin);
		}
		if !app.is_plugin_added::<VoxelMassPlugin>() {
			app.add_plugins(VoxelMassPlugin::default());
		}
		let mass_readers = app.world().resource::<VoxelMassReaders>().clone();
		app.world_mut().spawn((
			Name::new("VoxelStoreSource"),
			VoxelStoreSource::new(mass_readers),
		));
		app.register_producer_gather::<VoxelData, VoxelStoreSource>()
			.register_producer_gather::<NodeBoundsParts, VoxelStoreSource>()
			.register_producer_gather::<GridMassParts, VoxelStoreSource>()
			.register_ownership_fulfiller::<ChunkData, VoxelStoreSource>()
			.add_systems(BileDataSchedule, (
				voxel_store_source::dirty_store_edits.in_set(BileDataSystemSet::PropagateDirty),
				voxel_store_source::pass_store_data.in_set(BileDataSystemSet::PassData),
			));
	}
}
