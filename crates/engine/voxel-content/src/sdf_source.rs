use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DirtyState, Request, cancel_range::in_cancel_range, simple::{
		self,
		api::{CancelArgs as SimpleCancelArgs, SimpleFulfillerAPI, StoragePassDataArgs},
		ownership::{
			api::{DynOwnershipFulfillerParams, GainOwnershipArgs, OwnershipFulfillerAPI},
			storage::BileRegisterOwnershipFulfiller,
		},
	}, streaming::{api::{CancelArgs as StreamCancelArgs, StreamId, StreamRequestArgs}, gather::{self, BileRegisterGather, GatherFinishArgs, GatherPushArgs}},
};
use bile_math::NonZeroRegion;
use bile_scene::{NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use bile_tiles::TileIndex;
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;
use tile_data::{VoxelRegionResult, chunk_aligned, chunk_region};
use voxel_data::{grid::GridId, voxels::{VoxelRef, Voxels}};
use voxel_sources::{ChunkData, VoxelData, VoxelRequest, VoxelSourcesPlugin, chunk_ownership_tick};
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
	pending_bounds: Vec<(StreamId, SceneNodeId, DirtyState)>,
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
			.register_producer_gather::<NodeBoundsParts, SdfSource>()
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
			pending_bounds: Vec::new(),
		}
	}

	fn binding(&self, grid: GridId) -> Option<SdfGrid> {
		self.bindings.get(&grid).cloned()
	}

	fn active_region(binding: &SdfGrid, region: NonZeroRegion) -> Option<NonZeroRegion> {
		let Some((bounds_min, bounds_max)) = binding.sdf.bounds() else { return Some(region); };
		if !bounds_min.cmplt(bounds_max).all() {
			return None;
		}
		let bounds_region = NonZeroRegion::from_min_end(bounds_min.floor().as_ivec3(), bounds_max.ceil().as_ivec3())?;
		region.intersection(chunk_aligned(bounds_region))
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

fn build_sdf_region(
	binding: &SdfGrid,
	region: NonZeroRegion,
	active_region: NonZeroRegion,
	lod: u8,
	voxel: VoxelRef<'_>,
	negative_areas: &[NonZeroRegion],
	cancellation: &CancellationToken,
) -> Option<Voxels> {
	let step = step_for_lod(lod)?;
	let step_i32 = i32::try_from(step).ok()?;
	let step_f32 = step as f32;
	let sample_radius = sample_radius(binding.options, step);
	let grid_min = (active_region.min() - region.min()).div_euclid(IVec3::splat(step_i32));
	let grid_max = (active_region.max() - region.min()).div_euclid(IVec3::splat(step_i32));
	let origin = region.min().as_vec3();
	let local_sdf = |p: Vec3| {
		if cancellation.is_cancelled() {
			f32::MAX
		} else {
			(binding.sdf.sample(origin + p * step_f32) - sample_radius) / step_f32
		}
	};
	let mut voxels = Voxels::new_with_type(voxel.type_info());
	voxels.apply_sdf(
		grid_min.as_vec3(),
		(grid_max + IVec3::ONE).as_vec3(),
		&local_sdf,
		IVec2::splat(9),
		8,
		voxel,
	);
	if cancellation.is_cancelled() {
		return None;
	}
	let max_grid = UVec3::new(
		region.size().x.div_ceil(step),
		region.size().y.div_ceil(step),
		region.size().z.div_ceil(step),
	).as_ivec3();
	let sample_origin = region.min() + IVec3::splat(step_i32 / 2);
	for &neg in negative_areas {
		if cancellation.is_cancelled() { return None; }
		let lo = (neg.min() - sample_origin + IVec3::splat(step_i32 - 1)).div_euclid(IVec3::splat(step_i32)).max(IVec3::ZERO);
		let hi = (neg.end() - sample_origin + IVec3::splat(step_i32 - 1)).div_euclid(IVec3::splat(step_i32)).min(max_grid);
		if let Some(clear_region) = NonZeroRegion::from_min_end(lo, hi) {
			voxels.remove_area(clear_region.min().as_uvec3(), clear_region.size());
		}
	}
	(!voxels.is_empty()).then_some(voxels)
}

impl gather::ProducingNodeAPI<VoxelData> for SdfSource {
	fn request(&mut self, requests: &[StreamRequestArgs<VoxelData>]) {
		for req in requests {
			let stream_id = req.stream_id;
			let request = &req.request;
			let params = request.params;
			let Some(binding) = self.binding(params.grid) else {
				self.immediate_finishes.push((stream_id, params));
				continue;
			};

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

			let guard = FinishGuard { stream_id, sender: self.sender.clone() };
			let Some(active_region) = Self::active_region(&binding, params.area) else { continue; };
			let negative_areas: Vec<NonZeroRegion> = self.given_chunks.get(&params.grid)
				.into_iter()
				.flatten()
				.copied()
				.map(chunk_region)
				.filter(|area| area.intersects(active_region))
				.collect();
			if negative_areas.iter().any(|neg| neg.contains_region(active_region)) {
				continue;
			}
			let (region, lod, voxel_type) = (params.area, params.lod, params.voxel_type);

			AsyncPriorityTaskPool::get().spawn(1.0, async move {
				let _guard = guard;
				let _span = bevy::log::info_span!("SdfSource build").entered();
				let voxel = match voxel_type {
					Some(id) if binding.sdf.voxel().type_id() == id => binding.sdf.voxel(),
					Some(id) if binding.sdf.lod_voxel().type_id() == id => binding.sdf.lod_voxel(),
					_ if lod == 0 => binding.sdf.voxel(),
					_ => binding.sdf.lod_voxel(),
				};
				if let Some(voxels) = build_sdf_region(&binding, region, active_region, lod, voxel, &negative_areas, &cancellation)
					&& !cancellation.is_cancelled()
				{
					let _ = _guard.sender.send(SdfMessage::Voxels(stream_id, VoxelRegionResult { area: region, lod, voxels }));
				}
			});
		}
	}

	fn cancel(&mut self, cancels: &[StreamCancelArgs<'_, VoxelData>]) {
		for &StreamCancelArgs { params, latest, oldest } in cancels {
			let cancelled: Vec<_> = self.by_params.get(params).into_iter().flatten()
				.filter(|stream| self.streams.get(stream).is_some_and(|stream| in_cancel_range(stream.allowed_tick, latest, oldest)))
				.copied()
				.collect();
			for stream in cancelled {
				self.remove_stream(stream);
			}
		}
	}
}

impl SimpleFulfillerAPI<ChunkData> for SdfSource {
	fn cost(&self, requests: &[Request<ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		requests.iter().map(|request| {
			let (grid, chunk) = request.params;
			(self.bindings.contains_key(&grid) && self.given_chunks.get(&grid).is_none_or(|chunks| !chunks.contains(&chunk))).then_some(1.0)
		}).collect()
	}

	fn request(&mut self, requests: &mut [Option<Request<ChunkData>>]) {
		for request in requests {
			let Some(request) = request.take() else { continue };
			let (grid, chunk) = request.params;
			let chunk_area = chunk_region(chunk);
			let Some(binding) = self.binding(grid).filter(|binding| Self::active_region(binding, chunk_area).is_some()) else {
				self.immediate_chunk_passes.push(((grid, chunk), None));
				continue;
			};
			if let Some(in_flight) = self.chunk_requests.get_mut(&(grid, chunk)) {
				in_flight.allowed_ticks.push(request.allowed_tick);
				continue;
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
				let voxels = build_sdf_region(&binding, chunk_area, chunk_area, 0, binding.sdf.voxel(), &[], &cancellation).map(Arc::new);
				if !cancellation.is_cancelled() {
					let _ = sender.send(SdfMessage::Chunk((grid, chunk), id, voxels));
				}
			});
		}
	}

	fn cancel(&mut self, cancels: &[SimpleCancelArgs<'_, ChunkData>]) {
		for &SimpleCancelArgs { params, latest, oldest } in cancels {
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
}

impl OwnershipFulfillerAPI<ChunkData> for SdfSource {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, params: &[&(GridId, IVec3)]) {
		let tick = chunk_ownership_tick(ownership_params);
		for &&(grid, chunk) in params {
			if self.given_chunks.entry(grid).or_default().insert(chunk) {
				self.mark_in_flight_dirty(grid, chunk_region(chunk), tick);
			}
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, _: &mut [Option<GainOwnershipArgs<ChunkData>>]) {}
}

impl gather::ProducingNodeAPI<NodeBoundsParts> for SdfSource {
	fn request(&mut self, requests: &[StreamRequestArgs<NodeBoundsParts>]) {
		for req in requests {
			self.pending_bounds.push((req.stream_id, req.request.params, req.request.allowed_tick));
		}
	}

	fn cancel(&mut self, cancels: &[StreamCancelArgs<'_, NodeBoundsParts>]) {
		for &StreamCancelArgs { params: id, latest, oldest } in cancels {
			self.pending_bounds.retain(|&(_, pending_id, allowed_tick)| pending_id != *id || !in_cancel_range(allowed_tick, latest, oldest));
		}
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
	scene_nodes: Res<SceneNodeIndex>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut chunks: simple::api::DataPasser<ChunkData>,
	mut bounds: gather::DataPasser<NodeBoundsParts>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	for (stream_id, node_id, _) in std::mem::take(&mut node.pending_bounds) {
		if let Some(grid) = scene_nodes.entity(node_id)
			&& let Some(binding) = node.binding(grid)
			&& let Some((bounds_min, bounds_max)) = binding.sdf.bounds()
			&& bounds_min.cmplt(bounds_max).all()
			&& let Some(region) = NonZeroRegion::from_min_end(bounds_min.floor().as_ivec3(), bounds_max.ceil().as_ivec3())
		{
			bounds.push(&mut [Some(GatherPushArgs { source_entity: entity, stream_id, params: &node_id, dirty_state: DirtyState::UpToDate, data: chunk_aligned(region) })]);
		}
		bounds.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &node_id }]);
	}
	for (stream_id, params) in std::mem::take(&mut node.immediate_finishes) {
		voxels.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &params }]);
	}
	for (params, data) in std::mem::take(&mut node.immediate_chunk_passes) {
		chunks.pass_data(&mut [Some(StoragePassDataArgs { fulfiller: entity, params: &params, dirty_state: DirtyState::UpToDate, data })]);
	}
	for message in node.receiver.try_iter() {
		match message {
			SdfMessage::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxels.push(&mut [Some(GatherPushArgs { source_entity: entity, stream_id, params: &stream.request, dirty_state: stream.dirty_state, data: Arc::new(result) })]);
			}
			SdfMessage::Finished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxels.finish(&[GatherFinishArgs { source_entity: entity, stream_id, params: &stream.request }]);
			}
			SdfMessage::Chunk(params, id, data) => {
				if node.chunk_requests.get(&params).is_some_and(|state| state.id == id) {
					node.chunk_requests.remove(&params);
					chunks.pass_data(&mut [Some(StoragePassDataArgs { fulfiller: entity, params: &params, dirty_state: DirtyState::UpToDate, data })]);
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

fn step_for_lod(lod: u8) -> Option<u32> {
	1u32.checked_shl(lod as u32)
}
