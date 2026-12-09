use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DirtyState, Request,
	cancel_range::in_cancel_range,
	simple::{
		self,
		api::SimpleFulfillerAPI,
		ownership::{
			api::{DynOwnershipFulfillerParams, OwnershipFulfillerAPI},
			storage::BileRegisterOwnershipFulfiller,
		},
	},
	streaming::{api::StreamId, gather::{self, BileRegisterGather}},
};
use bile_math::NonZeroRegion;
use bile_tiles::TileIndex;
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use tile_data::{CHUNK_SIZE, VoxelRegionResult, chunk_aligned, chunk_origin, chunk_region, chunks_in};
use voxel_data::{grid::GridId, voxels::{VoxelRef, Voxels}};
use voxel_sources::{ChunkData, VoxelData, VoxelPresence, VoxelRequest, VoxelSourcesPlugin, chunk_ownership_tick};
use voxel_tasks::{AsyncPriorityTaskPool, CancellationToken};
use voxel_trees::sdf::Sdf;

/// Procedural SDF contract used by [`SdfSource`].
///
/// Coordinates are grid-local voxel coordinates. Negative distances are solid,
/// positive distances are empty, and zero is treated as solid.
pub trait VoxelSdf: Sdf + Send + Sync + 'static {
	fn voxel(&self) -> VoxelRef<'_>;

	fn lod_voxel(&self) -> VoxelRef<'_> {
		self.voxel()
	}

	fn bounds(&self) -> Option<(Vec3, Vec3)> {
		None
	}
}

#[derive(Clone, Copy, Debug)]
pub struct SdfSourceOptions {
	pub cost: u32,
	pub sample_radius_scale: f32,
}

impl Default for SdfSourceOptions {
	fn default() -> Self {
		Self { cost: 10, sample_radius_scale: 0.0 }
	}
}

enum SdfMessage {
	Voxels(StreamId, VoxelRegionResult),
	Finished(StreamId),
	Chunk((GridId, IVec3), u64, Option<Arc<Voxels>>),
}

struct SdfChunkRequest {
	id: u64,
	allowed_ticks: Vec<DirtyState>,
	cancellation: CancellationToken,
}

struct FinishGuard {
	stream_id: StreamId,
	sender: Sender<SdfMessage>,
}

impl Drop for FinishGuard {
	fn drop(&mut self) {
		let _ = self.sender.send(SdfMessage::Finished(self.stream_id));
	}
}

struct SdfStream {
	request: VoxelRequest,
	allowed_tick: DirtyState,
	cancellation: CancellationToken,
	dirty_state: DirtyState,
	finished: bool,
}

/// Generates the voxels of the grids with an [`SdfGrid`].
#[derive(Component)]
pub struct SdfSource {
	bindings: FxHashMap<GridId, SdfGrid>,
	given_chunks: FxHashMap<GridId, FxHashSet<IVec3>>,
	next_chunk_request_id: u64,
	chunk_requests: FxHashMap<(GridId, IVec3), SdfChunkRequest>,
	immediate_chunk_passes: Vec<((GridId, IVec3), Option<Arc<Voxels>>)>,
	sender: Sender<SdfMessage>,
	receiver: Receiver<SdfMessage>,
	streams: FxHashMap<StreamId, SdfStream>,
	by_params: FxHashMap<VoxelRequest, FxHashSet<StreamId>>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<(StreamId, VoxelRequest)>,
	pending_presence: Vec<(StreamId, GridId, DirtyState)>,
}

#[derive(Default)]
pub struct SdfSourcePlugin;

impl Plugin for SdfSourcePlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<VoxelSourcesPlugin>() {
			app.add_plugins(VoxelSourcesPlugin);
		}
		app.world_mut().spawn((Name::new("SdfSource"), SdfSource::new()));
		app.register_producer_gather::<VoxelData, SdfSource>()
			.register_producer_gather::<VoxelPresence, SdfSource>()
			.register_ownership_fulfiller::<ChunkData, SdfSource>()
			.add_systems(PreUpdate, sync_sdf_bindings)
			.add_systems(BileDataSchedule, pass_sdf_data.in_set(BileDataSystemSet::PassData));
	}
}

/// The SDF a grid's voxels are generated from.
#[derive(Component, Clone)]
pub struct SdfGrid {
	sdf: Arc<dyn VoxelSdf>,
	options: SdfSourceOptions,
}

impl SdfGrid {
	pub fn new<S: VoxelSdf>(sdf: S) -> Self {
		Self::with_options(sdf, SdfSourceOptions::default())
	}

	pub fn with_options<S: VoxelSdf>(sdf: S, options: SdfSourceOptions) -> Self {
		Self { sdf: Arc::new(sdf), options }
	}
}

impl SdfSource {
	pub fn new() -> Self {
		let (sender, receiver) = crossbeam_channel::unbounded();
		Self {
			bindings: FxHashMap::default(),
			given_chunks: FxHashMap::default(),
			next_chunk_request_id: 0,
			chunk_requests: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			sender,
			receiver,
			streams: FxHashMap::default(),
			by_params: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			pending_presence: Vec::new(),
		}
	}

	fn binding(&self, grid: GridId) -> Option<SdfGrid> {
		self.bindings.get(&grid).cloned()
	}

	fn might_intersect_region(binding: &SdfGrid, region: NonZeroRegion) -> bool {
		let Some((bounds_min, bounds_max)) = binding.sdf.bounds() else { return true };
		if !bounds_min.cmplt(bounds_max).all() {
			return false;
		}
		let (region_min, region_max) = (region.min().as_vec3(), region.end().as_vec3());
		region_min.cmplt(bounds_max).all() && region_max.cmpgt(bounds_min).all()
	}

	fn mark_in_flight_dirty(&mut self, grid: GridId, region: NonZeroRegion, tick: u64) {
		let Some(index) = self.requests.get(&grid) else { return };
		let mut overlapping = Vec::new();
		index.for_each_overlapping(region, |request| overlapping.push(request));
		for request in overlapping {
			for stream_id in self.by_params.get(&request).into_iter().flatten() {
				if let Some(stream) = self.streams.get_mut(stream_id)
					&& !stream.finished
				{
					stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
				}
			}
		}
	}

	fn remove_stream(&mut self, stream_id: StreamId) {
		let Some(stream) = self.streams.remove(&stream_id) else { return };
		stream.cancellation.cancel();
		let Some(streams) = self.by_params.get_mut(&stream.request) else { return };
		streams.remove(&stream_id);
		if !streams.is_empty() { return; }
		self.by_params.remove(&stream.request);
		if let Some(index) = self.requests.get_mut(&stream.request.grid) {
			index.remove(stream.request);
			if index.is_empty() { self.requests.remove(&stream.request.grid); }
		}
	}
}

fn build_sdf_chunk(binding: &SdfGrid, chunk: IVec3, step: u32, voxel: VoxelRef<'_>, cancellation: &CancellationToken) -> Option<Voxels> {
	let sample_radius = sample_radius(binding.options, step);
	let step_f32 = step as f32;
	let chunk_extent = IVec3::splat(CHUNK_SIZE as i32 / step as i32);
	let origin = chunk_origin(chunk).as_vec3();
	let local_sdf = |p: Vec3| {
		if cancellation.is_cancelled() {
			f32::MAX
		} else {
			(binding.sdf.sample(origin + p * step_f32) - sample_radius) / step_f32
		}
	};
	let mut voxels = Voxels::new_with_type(voxel.type_info());
	voxels.apply_sdf(
		Vec3::ZERO,
		chunk_extent.as_vec3(),
		&local_sdf,
		IVec2::splat(9),
		8,
		voxel,
	);
	(!voxels.is_empty()).then_some(voxels)
}

impl gather::ProducingNodeAPI<VoxelData> for SdfSource {
	fn request(&mut self, stream_id: StreamId, request: Request<VoxelData>) {
		let params = request.params;
		let Some(binding) = self.binding(params.grid) else {
			self.immediate_finishes.push((stream_id, params));
			return;
		};
		let guard = FinishGuard { stream_id, sender: self.sender.clone() };

		let cancellation = CancellationToken::new();
		self.streams.insert(stream_id, SdfStream {
			request: params,
			allowed_tick: request.allowed_tick,
			cancellation: cancellation.clone(),
			dirty_state: DirtyState::UpToDate,
			finished: false,
		});
		self.by_params.entry(params).or_default().insert(stream_id);
		self.requests.entry(params.grid).or_default().insert(params);

		let given = self.given_chunks.get(&params.grid);
		let owned_chunks: Vec<_> = chunks_in(params.area)
			.filter(|chunk| given.is_none_or(|chunks| !chunks.contains(chunk)))
			.filter(|&chunk| Self::might_intersect_region(&binding, chunk_region(chunk)))
			.collect();
		if owned_chunks.is_empty() { return; }
		let (region, lod, voxel_type) = (params.area, params.lod, params.voxel_type);

		AsyncPriorityTaskPool::get().spawn(1.0, async move {
			let _guard = guard;
			let _span = bevy::log::info_span!("SdfSource build").entered();
			let step = step_for_lod(lod);
			let voxel = match voxel_type {
				Some(id) if binding.sdf.voxel().type_id() == id => binding.sdf.voxel(),
				Some(id) if binding.sdf.lod_voxel().type_id() == id => binding.sdf.lod_voxel(),
				_ if lod == 0 => binding.sdf.voxel(),
				_ => binding.sdf.lod_voxel(),
			};
			let mut merged: Option<Voxels> = None;

			for chunk in owned_chunks {
				if cancellation.is_cancelled() {
					break;
				}
				if let Some(voxels) = build_sdf_chunk(&binding, chunk, step, voxel, &cancellation) {
					let offset = (chunk_origin(chunk) - region.min()) / step as i32;
					merged.get_or_insert_with(|| Voxels::new_with_type(voxel.type_info())).merge_from(&voxels, offset);
				}
			}
			if !cancellation.is_cancelled() && let Some(voxels) = merged {
				let _ = _guard.sender.send(SdfMessage::Voxels(stream_id, VoxelRegionResult { area: region, lod, voxels }));
			}
		});
	}

	fn cancel(&mut self, params: &VoxelRequest, latest: DirtyState, oldest: Option<u64>) {
		let cancelled: Vec<_> = self.by_params.get(params).into_iter().flatten()
			.filter(|stream| self.streams.get(stream).is_some_and(|stream| in_cancel_range(stream.allowed_tick, latest, oldest)))
			.copied()
			.collect();
		for stream in cancelled {
			self.remove_stream(stream);
		}
	}
}

impl SimpleFulfillerAPI<ChunkData> for SdfSource {
	fn cost(&self, request: &Request<ChunkData>) -> Option<f32> {
		let (grid, chunk) = request.params;
		(self.bindings.contains_key(&grid) && self.given_chunks.get(&grid).is_none_or(|chunks| !chunks.contains(&chunk))).then_some(1.0)
	}

	fn request(&mut self, request: Request<ChunkData>) {
		let (grid, chunk) = request.params;
		let Some(binding) = self.binding(grid).filter(|binding| Self::might_intersect_region(binding, chunk_region(chunk))) else {
			self.immediate_chunk_passes.push(((grid, chunk), None));
			return;
		};
		if let Some(in_flight) = self.chunk_requests.get_mut(&(grid, chunk)) {
			in_flight.allowed_ticks.push(request.allowed_tick);
			return;
		}
		let id = self.next_chunk_request_id;
		self.next_chunk_request_id += 1;
		let cancellation = CancellationToken::new();
		let sender = self.sender.clone();
		self.chunk_requests.insert((grid, chunk), SdfChunkRequest {
			id,
			allowed_ticks: vec![request.allowed_tick],
			cancellation: cancellation.clone(),
		});
		AsyncPriorityTaskPool::get().spawn(1.0, async move {
			let _span = bevy::log::info_span!("SdfSource chunk build").entered();
			if cancellation.is_cancelled() { return; }
			let voxels = build_sdf_chunk(&binding, chunk, 1, binding.sdf.voxel(), &cancellation).map(Arc::new);
			if !cancellation.is_cancelled() {
				let _ = sender.send(SdfMessage::Chunk((grid, chunk), id, voxels));
			}
		});
	}

	fn cancel(&mut self, params: &(GridId, IVec3), latest: DirtyState, oldest: Option<u64>) {
		if in_cancel_range(DirtyState::UpToDate, latest, oldest) {
			self.immediate_chunk_passes.retain(|(pending, _)| pending != params);
		}
		if let Some(in_flight) = self.chunk_requests.get_mut(params) {
			in_flight.allowed_ticks.retain(|&allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
			if in_flight.allowed_ticks.is_empty() {
				in_flight.cancellation.cancel();
				self.chunk_requests.remove(params);
			}
		}
	}
}

impl OwnershipFulfillerAPI<ChunkData> for SdfSource {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, &(grid, chunk): &(GridId, IVec3)) {
		if self.given_chunks.entry(grid).or_default().insert(chunk) {
			self.mark_in_flight_dirty(grid, chunk_region(chunk), chunk_ownership_tick(ownership_params));
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, _: &(GridId, IVec3), _: DirtyState, _: Option<Option<Arc<Voxels>>>) {}
}

impl gather::ProducingNodeAPI<VoxelPresence> for SdfSource {
	fn request(&mut self, stream_id: StreamId, request: Request<VoxelPresence>) {
		self.pending_presence.push((stream_id, request.params, request.allowed_tick));
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		self.pending_presence.retain(|&(_, pending_grid, allowed_tick)| pending_grid != *grid || !in_cancel_range(allowed_tick, latest, oldest));
	}
}

fn sync_sdf_bindings(
	mut node: Single<&mut SdfSource>,
	bound: Query<(Entity, &SdfGrid), Changed<SdfGrid>>,
	mut unbound: RemovedComponents<SdfGrid>,
) {
	for grid in unbound.read() {
		node.bindings.remove(&grid);
		node.given_chunks.remove(&grid);
	}
	for (grid, binding) in &bound {
		node.bindings.insert(grid, binding.clone());
	}
}

fn pass_sdf_data(
	node: Single<(Entity, &mut SdfSource)>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut chunks: simple::api::DataPasser<ChunkData>,
	mut presence: gather::DataPasser<VoxelPresence>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	for (stream_id, grid, _) in std::mem::take(&mut node.pending_presence) {
		if let Some(binding) = node.binding(grid)
			&& let Some((bounds_min, bounds_max)) = binding.sdf.bounds()
			&& bounds_min.cmplt(bounds_max).all()
			&& let Some(region) = NonZeroRegion::from_min_end(bounds_min.floor().as_ivec3(), bounds_max.ceil().as_ivec3())
		{
			presence.push(entity, stream_id, &grid, DirtyState::UpToDate, chunk_aligned(region));
		}
		presence.finish(entity, stream_id, &grid);
	}
	for (stream_id, params) in std::mem::take(&mut node.immediate_finishes) {
		voxels.finish(entity, stream_id, &params);
	}
	for (params, data) in std::mem::take(&mut node.immediate_chunk_passes) {
		chunks.pass_data(entity, &params, DirtyState::UpToDate, data);
	}
	for message in node.receiver.try_iter() {
		match message {
			SdfMessage::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxels.push(entity, stream_id, &stream.request, stream.dirty_state, Arc::new(result));
			}
			SdfMessage::Finished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxels.finish(entity, stream_id, &stream.request);
			}
			SdfMessage::Chunk(params, id, data) => {
				if node.chunk_requests.get(&params).is_some_and(|state| state.id == id) {
					node.chunk_requests.remove(&params);
					chunks.pass_data(entity, &params, DirtyState::UpToDate, data);
				}
			}
		}
	}
}

pub fn sdf_source() -> SdfSource {
	SdfSource::new()
}

impl Default for SdfSource {
	fn default() -> Self {
		Self::new()
	}
}

fn sample_radius(options: SdfSourceOptions, step: u32) -> f32 {
	let scale = options.sample_radius_scale.max(0.0);
	if scale == 0.0 {
		0.0
	} else {
		Vec3::splat(step as f32).length() * 0.5 * scale
	}
}

fn step_for_lod(lod: u8) -> u32 {
	1u32 << lod
}
