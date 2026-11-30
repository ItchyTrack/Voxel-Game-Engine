use std::collections::HashSet;
use std::sync::{Arc, Mutex};

use bevy::prelude::*;
use voxel_data::grid::GridId;
use voxel_sources::{PresenceSink, SourceRequest, VoxelSink, VoxelSource};
use voxel_tasks::CancellationToken;

use super::presence::ClientPresenceRegistry;
use super::voxel_load::ClientLoadRegistry;
use crate::ReplicateVoxels;

#[derive(Default)]
pub(super) struct ClientChunkSourceState {
	pub presence: Mutex<ClientPresenceRegistry>,
	pub loads: Mutex<ClientLoadRegistry>,
	pub remote_grids: Mutex<HashSet<GridId>>,
}

/// Loads the voxels of replicated grids from the server. The node and the resource share the state.
#[derive(Clone, Default, Resource)]
pub struct ClientChunkSource {
	pub(super) state: Arc<ClientChunkSourceState>,
}

impl VoxelSource for ClientChunkSource {
	fn serves(&self, grid: GridId) -> bool {
		self.state.remote_grids.lock().unwrap().contains(&grid)
	}

	fn request_voxels(&mut self, request: SourceRequest, sink: VoxelSink) {
		let SourceRequest { request, owned_chunks, cancellation } = request;
		self.state.loads.lock().unwrap().request_voxels(sink, cancellation, request, owned_chunks.into_iter().collect());
	}

	fn request_presence(&mut self, grid: GridId, sink: PresenceSink) {
		// The presence is not cancelled on its own, it is done when the server finished it
		self.state.presence.lock().unwrap().request(sink, CancellationToken::new(), grid);
	}
}

/// Right away, requests for the grid can be made from any schedule.
pub(super) fn register_remote_voxel_grid(add: On<Add<ReplicateVoxels>>, source: Res<ClientChunkSource>) {
	source.state.remote_grids.lock().unwrap().insert(add.entity);
}
