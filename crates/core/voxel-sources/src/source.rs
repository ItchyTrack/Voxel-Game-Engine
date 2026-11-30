use bevy::math::IVec3;
use bile_data::streaming::api::StreamId;
use bile_math::NonZeroRegion;
use crossbeam_channel::Sender;
use tile_data::VoxelRegionResult;
use voxel_data::{grid::GridId, voxels::Voxels};
use voxel_tasks::CancellationToken;

use crate::{SourceId, VoxelOwnership, VoxelRequest};

/// A source of voxels. Every source is its own Bile node, a [`crate::VoxelSourceNode`], and a request is gathered
/// from every source that serves its grid. Each passes the chunks it owns, see [`crate::VoxelOwnership`].
pub trait VoxelSource: Send + Sync + 'static {
	/// Generators own the chunks of the grids they serve until they are transferred away. Other sources (the store)
	/// own only what is transferred to them.
	const OWNS_BY_DEFAULT: bool = true;

	/// Called once when the source is added, with its id and the ownership it shares with the other sources.
	fn init(&mut self, _id: SourceId, _ownership: VoxelOwnership) {}

	/// Whether the source has voxels of the grid. Only the requests of those grids reach it.
	fn serves(&self, grid: GridId) -> bool;

	/// Streams the voxels of the owned chunks of a request through the sink. The stream is finished when the sink is
	/// dropped.
	fn request_voxels(&mut self, request: SourceRequest, sink: VoxelSink);

	/// Streams the regions where the grid has voxels through the sink. The stream is finished when the sink is dropped.
	fn request_presence(&mut self, grid: GridId, sink: PresenceSink);
}

pub struct SourceRequest {
	pub request: VoxelRequest,
	/// The chunks of the request's area the source owns. Never empty.
	pub owned_chunks: Vec<IVec3>,
	pub cancellation: CancellationToken,
}

pub(crate) enum SourceMessage {
	Voxels(StreamId, VoxelRegionResult),
	VoxelsFinished(StreamId),
	Presence(StreamId, NonZeroRegion),
	PresenceFinished(StreamId),
}

/// Where a source streams the voxels of one request, from any thread.
pub struct VoxelSink {
	stream: StreamId,
	sender: Sender<SourceMessage>,
}

impl VoxelSink {
	pub(crate) fn new(stream: StreamId, sender: Sender<SourceMessage>) -> Self { Self { stream, sender } }

	pub fn voxels(&self, area: NonZeroRegion, lod: u8, voxels: Voxels) {
		let _ = self.sender.send(SourceMessage::Voxels(self.stream, VoxelRegionResult { area, lod, voxels }));
	}
}

impl Drop for VoxelSink {
	fn drop(&mut self) {
		let _ = self.sender.send(SourceMessage::VoxelsFinished(self.stream));
	}
}

/// Where a source streams the presence of one grid, from any thread.
pub struct PresenceSink {
	stream: StreamId,
	sender: Sender<SourceMessage>,
}

impl PresenceSink {
	pub(crate) fn new(stream: StreamId, sender: Sender<SourceMessage>) -> Self { Self { stream, sender } }

	pub fn region(&self, region: NonZeroRegion) {
		let _ = self.sender.send(SourceMessage::Presence(self.stream, region));
	}
}

impl Drop for PresenceSink {
	fn drop(&mut self) {
		let _ = self.sender.send(SourceMessage::PresenceFinished(self.stream));
	}
}
