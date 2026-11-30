mod binding;
mod data;
pub mod edit;
mod gatherer;
mod node;
mod ownership;
mod source;

use bevy::prelude::*;
use bile_data::{
	BileDataPlugin, BileDataSchedule, BileDataSystemSet,
	streaming::{gather::BileRegisterGather, storage::BileAddStreamingStorage},
};

pub use crate::{
	binding::GridBoundSource,
	data::{VoxelData, VoxelPresence, VoxelRegion, VoxelRequest},
	gatherer::{Gathered, StreamGatherer},
	node::VoxelSourceNode,
	ownership::{SourceId, VoxelOwnership, VoxelSourceChanged},
	source::{PresenceSink, SourceRequest, VoxelSink, VoxelSource},
};

#[derive(Resource, Default)]
struct SourceIds(usize);

pub trait VoxelSourcesAppExt {
	/// Spawns the Bile node of the source. Requests are gathered from every source that serves their grid.
	fn add_voxel_source<S: VoxelSource>(&mut self, source: S) -> &mut Self;

	/// Adds the source, it serves the grids with its binding component.
	fn add_grid_bound_voxel_source<S: GridBoundSource>(&mut self, source: S) -> &mut Self;
}

impl VoxelSourcesAppExt for App {
	fn add_voxel_source<S: VoxelSource>(&mut self, mut source: S) -> &mut Self {
		if !self.is_plugin_added::<VoxelSourcesPlugin>() {
			self.add_plugins(VoxelSourcesPlugin);
		}
		let mut ids = self.world_mut().get_resource_or_init::<SourceIds>();
		let id = SourceId(ids.0);
		ids.0 += 1;
		let ownership = self.world().resource::<VoxelOwnership>().clone();
		source.init(id, ownership.clone());
		self.world_mut().spawn((Name::new(std::any::type_name::<S>()), VoxelSourceNode::new(id, source, ownership)));
		self.register_producer_gather::<VoxelData, VoxelSourceNode<S>>()
			.register_producer_gather::<VoxelPresence, VoxelSourceNode<S>>()
			.add_systems(BileDataSchedule, node::pass_source_data::<S>.in_set(BileDataSystemSet::PassData))
	}

	fn add_grid_bound_voxel_source<S: GridBoundSource>(&mut self, source: S) -> &mut Self {
		self.add_voxel_source(source)
			.add_systems(PreUpdate, binding::sync_grid_bindings::<S>)
	}
}

#[derive(Default)]
pub struct VoxelSourcesPlugin;

impl Plugin for VoxelSourcesPlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<BileDataPlugin>() {
			app.add_plugins(BileDataPlugin);
		}
		app.add_streaming_storage::<VoxelData>()
			.add_streaming_storage::<VoxelPresence>()
			.init_resource::<VoxelOwnership>()
			.add_message::<VoxelSourceChanged>();
	}
}
