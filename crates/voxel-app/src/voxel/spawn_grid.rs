use bevy::prelude::*;
use basic_voxel::BasicVoxel;
use bile_scene::SceneNodeId;
use voxel_content::{StreamingVoxels, VoxelStoreSource};
use voxel_data::grid::Grid;
use voxel_lightyear::ReplicateVoxels;
use voxel_sources::edit::GridEditIdManager;

pub fn spawn_grid(
	commands: &mut Commands,
	store: &mut VoxelStoreSource,
	parent: Option<Entity>,
	transform: Transform,
	voxels: StreamingVoxels,
	extra: impl Bundle,
) {
	let child = commands
		.spawn((transform, SceneNodeId::new(), Grid::new::<BasicVoxel>(), GridEditIdManager::default(), ReplicateVoxels, extra))
		.id();
	if let Some(parent) = parent { commands.entity(parent).add_child(child); }
	store.insert_chunk_data(child, voxels.into_chunk_data());
}
