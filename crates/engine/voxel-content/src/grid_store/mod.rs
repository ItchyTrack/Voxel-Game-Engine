mod edit_api;
mod grid_store;
mod voxel_store_source;

pub use edit_api::GridStoreEditApi;
pub use grid_store::GridStore;
pub use voxel_store_source::{StoreAcquisitionNode, VoxelStoreSource};

use bevy::prelude::*;
use bevy_trait_query::RegisterExt;
use bile_data::{
	BileDataSchedule, BileDataSystemSet,
	streaming::{api::RequesterAPI, gather::BileRegisterGather},
};
use voxel_mass::{GridMassParts, VoxelMassPlugin, VoxelMassReaders};
use voxel_sources::{VoxelData, VoxelOwnership, VoxelPresence, VoxelSourcesPlugin};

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
		let ownership = app.world().resource::<VoxelOwnership>().clone();
		let id = ownership.register_source();
		let mass_readers = app.world().resource::<VoxelMassReaders>().clone();
		app.world_mut().spawn((Name::new("Voxel Store Acquisitions"), StoreAcquisitionNode::default()));
		app.world_mut().spawn((
			Name::new("VoxelStoreSource"),
			VoxelStoreSource::new(id, ownership, mass_readers),
		));
		app.register_producer_gather::<VoxelData, VoxelStoreSource>()
			.register_producer_gather::<VoxelPresence, VoxelStoreSource>()
			.register_producer_gather::<GridMassParts, VoxelStoreSource>()
			.register_component_as::<dyn RequesterAPI<VoxelData>, StoreAcquisitionNode>()
			.add_systems(BileDataSchedule, (
				voxel_store_source::dirty_store_edits.in_set(BileDataSystemSet::PropagateDirty),
				voxel_store_source::complete_store_acquisitions.in_set(BileDataSystemSet::Request),
				voxel_store_source::pass_store_data.in_set(BileDataSystemSet::PassData),
			));
	}
}
