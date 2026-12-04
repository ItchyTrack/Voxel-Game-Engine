mod edit_api;
mod grid_store;
mod voxel_store_source;

pub use edit_api::GridStoreEditApi;
pub use grid_store::GridStore;
pub use voxel_store_source::{StoreAcquisitionNode, VoxelStoreSource};

use bevy::prelude::*;
use bevy_trait_query::RegisterExt;
use bile_data::{BileDataSchedule, BileDataSystemSet, streaming::api::RequesterAPI};
use voxel_mass::{VoxelMassReaders, VoxelMassSourceAppExt};
use voxel_sources::{VoxelData, VoxelSourcesAppExt};

#[derive(Default)]
pub struct VoxelStoreSourcePlugin;

impl Plugin for VoxelStoreSourcePlugin {
	fn build(&self, app: &mut App) {
		let mass_readers = app.world().resource::<VoxelMassReaders>().clone();
		app.world_mut().spawn((Name::new("Voxel Store Acquisitions"), StoreAcquisitionNode::default()));
		app.add_voxel_source(VoxelStoreSource::new(mass_readers))
			.add_voxel_mass_source::<VoxelStoreSource>()
			.register_component_as::<dyn RequesterAPI<VoxelData>, StoreAcquisitionNode>()
			.add_systems(BileDataSchedule, (
				voxel_store_source::dirty_store_edits.in_set(BileDataSystemSet::PropagateDirty),
				voxel_store_source::complete_store_acquisitions.in_set(BileDataSystemSet::Request),
			));
	}
}
