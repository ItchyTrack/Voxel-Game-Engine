use std::sync::Arc;

use bevy::prelude::*;
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DirtyState, ParamId, cancel_range::in_cancel_range, simple::{
		api as simple_api,
		ownership::{
			api::{DynOwnershipFulfillerParams, GainOwnershipArgs, OwnershipFulfillerAPI},
			storage::BileRegisterOwnershipFulfiller,
		},
	}, streaming::{api as streaming_api, gather::{self, BileRegisterGather, GatherFinishArgs, GatherPushArgs}},
};
use bile_math::NonZeroRegion;
use bile_scene::{NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use bile_tiles::{TileIndex, TileKeySet};
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::FxHashMap;
use smallvec::SmallVec;
use tile_data::{VoxelRegionResult, chunk_aligned, chunk_region};
use voxel_data::{grid::GridId, voxels::{VoxelRef, Voxels}};
use voxel_sources::{ChunkData, ChunkKey, VoxelData, VoxelRequest, VoxelSourcesPlugin, chunk_ownership_tick};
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
	Voxels(streaming_api::StreamId, VoxelRegionResult),
	Finished(streaming_api::StreamId),
	Chunk((GridId, IVec3), u64, Option<Arc<Voxels>>),
}

struct SdfChunkRequest {
	id: u64,
	allowed_ticks: Vec<DirtyState>,
	cancellation: CancellationToken,
}

struct FinishGuard {
	stream_id: streaming_api::StreamId,
	sender: Sender<SdfMessage>,
}

impl Drop for FinishGuard {
	fn drop(&mut self) {
		let _ = self.sender.send(SdfMessage::Finished(self.stream_id));
	}
}

struct SdfStream {
	allowed_tick: DirtyState,
	cancellation: CancellationToken,
	dirty_state: DirtyState,
	finished: bool,
}

struct ChunkActiveState {
	param_id: ParamId,
	waiting: SmallVec<[DirtyState; 2]>,
	delivered: bool,
}

/// Generates the voxels of the grids with an [`SdfGrid`].
#[derive(Component)]
pub struct SdfSource {
	bindings: FxHashMap<GridId, SdfGrid>,
	given_chunks: FxHashMap<GridId, TileKeySet<ChunkKey>>,
	next_chunk_request_id: u64,
	chunk_requests: FxHashMap<(GridId, IVec3), SdfChunkRequest>,
	active_chunks: FxHashMap<(GridId, IVec3), ChunkActiveState>,
	chunk_by_param: FxHashMap<ParamId, (GridId, IVec3)>,
	immediate_chunk_passes: Vec<((GridId, IVec3), Option<Arc<Voxels>>)>,
	sender: Sender<SdfMessage>,
	receiver: Receiver<SdfMessage>,
	streams: FxHashMap<streaming_api::StreamId, SdfStream>,
	voxel_param_ids: FxHashMap<VoxelRequest, ParamId>,
	voxel_by_param: FxHashMap<ParamId, (VoxelRequest, SmallVec<[streaming_api::StreamId; 1]>)>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<streaming_api::StreamId>,
	pending_bounds: Vec<(streaming_api::StreamId, SceneNodeId, ParamId, DirtyState)>,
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
			active_chunks: FxHashMap::default(),
			chunk_by_param: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			sender,
			receiver,
			streams: FxHashMap::default(),
			voxel_param_ids: FxHashMap::default(),
			voxel_by_param: FxHashMap::default(),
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

	fn mark_in_flight_dirty_regions(&mut self, grid: GridId, regions: &[NonZeroRegion], tick: u64) {
		let Self { requests, voxel_param_ids, voxel_by_param, streams, .. } = self;
		let Some(index) = requests.get(&grid) else { return };
		index.for_each_overlapping_any(regions, |request| {
			if let Some(&param_id) = voxel_param_ids.get(&request)
				&& let Some((_, stream_list)) = voxel_by_param.get(&param_id)
			{
				for stream_id in stream_list {
					if let Some(stream) = streams.get_mut(stream_id)
						&& !stream.finished
					{
						stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
					}
				}
			}
		});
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
	fn request(&mut self, requests: &[streaming_api::RequestArgs<VoxelData>]) {
		let mut added_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
		for req in requests {
			let stream_id = req.stream_id;
			let param_id = req.param_id;
			let params = req.params;
			let Some(binding) = self.binding(params.grid) else {
				self.immediate_finishes.push(stream_id);
				continue;
			};

			let cancellation = CancellationToken::new();
			self.streams.insert(stream_id, SdfStream {
				allowed_tick: req.allowed_tick,
				cancellation: cancellation.clone(),
				dirty_state: DirtyState::UpToDate,
				finished: false,
			});
			self.voxel_param_ids.insert(params, param_id);
			let (_, entry) = self.voxel_by_param.entry(param_id).or_insert_with(|| (params, SmallVec::new()));
			if entry.is_empty() {
				added_requests.push(params);
			}
			entry.push(stream_id);

			let guard = FinishGuard { stream_id, sender: self.sender.clone() };
			let Some(active_region) = Self::active_region(&binding, params.area) else { continue; };
			let mut negative_areas = Vec::new();
			if let Some(given) = self.given_chunks.get(&params.grid) {
				given.for_each_overlapping(active_region, |ChunkKey(chunk)| {
					negative_areas.push(chunk_region(chunk));
				});
			}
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
		if !added_requests.is_empty() {
			added_requests.sort_by_key(|req| req.grid);
			for chunk in added_requests.chunk_by(|a, b| a.grid == b.grid) {
				self.requests.entry(chunk[0].grid).or_default().insert_batch(chunk.iter().copied());
			}
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		let mut removed_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some((_, streams)) = self.voxel_by_param.get_mut(&param_id) else { continue };
			streams.retain(|stream_id| {
				let cancel = self.streams.get(stream_id).is_some_and(|stream| in_cancel_range(stream.allowed_tick, latest, oldest));
				if cancel && let Some(stream) = self.streams.remove(stream_id) {
					stream.cancellation.cancel();
				}
				!cancel
			});
			if streams.is_empty() {
				let (params, _) = self.voxel_by_param.remove(&param_id).expect("checked Some");
				self.voxel_param_ids.remove(&params);
				removed_requests.push(params);
			}
		}
		if !removed_requests.is_empty() {
			removed_requests.sort_by_key(|req| req.grid);
			for chunk in removed_requests.chunk_by(|a, b| a.grid == b.grid) {
				let grid = chunk[0].grid;
				if let Some(index) = self.requests.get_mut(&grid) {
					index.remove_batch(chunk.iter().copied());
					if index.is_empty() {
						self.requests.remove(&grid);
					}
				}
			}
		}
	}
}

impl simple_api::SimpleFulfillerAPI<ChunkData> for SdfSource {
	fn cost(&self, requests: &[simple_api::CostArgs<'_, ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		requests.iter().map(|request| {
			let &(grid, chunk) = request.params;
			(self.bindings.contains_key(&grid) && self.given_chunks.get(&grid).is_none_or(|chunks| !chunks.contains(ChunkKey(chunk)))).then_some(1.0)
		}).collect()
	}

	fn request(&mut self, requests: &mut [Option<simple_api::RequestArgs<ChunkData>>]) {
		for request in requests {
			let Some(simple_api::RequestArgs { param_id, params: (grid, chunk), allowed_tick }) = request.take() else { continue };
			self.chunk_by_param.insert(param_id, (grid, chunk));
			let active = self.active_chunks.entry((grid, chunk)).or_insert_with(|| ChunkActiveState {
				param_id,
				waiting: SmallVec::new(),
				delivered: false,
			});
			active.param_id = param_id;
			active.waiting.push(allowed_tick);
			let chunk_area = chunk_region(chunk);
			let Some(binding) = self.binding(grid).filter(|binding| Self::active_region(binding, chunk_area).is_some()) else {
				self.immediate_chunk_passes.push(((grid, chunk), None));
				continue;
			};
			if let Some(in_flight) = self.chunk_requests.get_mut(&(grid, chunk)) {
				in_flight.allowed_ticks.push(allowed_tick);
				continue;
			}
			let id = self.next_chunk_request_id;
			self.next_chunk_request_id += 1;
			let cancellation = CancellationToken::new();
			let sender = self.sender.clone();
			self.chunk_requests.insert((grid, chunk), SdfChunkRequest {
				id,
				allowed_ticks: vec![allowed_tick],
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

	fn cancel(&mut self, cancels: &[simple_api::CancelArgs]) {
		for &simple_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some(&key) = self.chunk_by_param.get(&param_id) else { continue };
			if in_cancel_range(DirtyState::UpToDate, latest, oldest) {
				self.immediate_chunk_passes.retain(|&(pending, _)| pending != key);
			}
			if let Some(in_flight) = self.chunk_requests.get_mut(&key) {
				in_flight.allowed_ticks.retain(|&allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
				if in_flight.allowed_ticks.is_empty() {
					in_flight.cancellation.cancel();
					self.chunk_requests.remove(&key);
				}
			}
			if let Some(active) = self.active_chunks.get_mut(&key) {
				active.waiting.retain(|&mut allowed_tick| !in_cancel_range(allowed_tick, latest, oldest));
				if latest == DirtyState::UpToDate && oldest.is_none() {
					active.delivered = false;
				}
				if !active.delivered && active.waiting.is_empty() {
					self.active_chunks.remove(&key);
					self.chunk_by_param.remove(&param_id);
				}
			}
		}
	}
}

impl OwnershipFulfillerAPI<ChunkData> for SdfSource {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, params: &[&(GridId, IVec3)]) {
		let tick = chunk_ownership_tick(ownership_params);
		let mut by_grid = SmallVec::<[(GridId, ChunkKey); 8]>::new();
		by_grid.extend(params.iter().map(|&&(grid, chunk)| (grid, ChunkKey(chunk))));
		if by_grid.is_empty() { return; }
		by_grid.sort_by_key(|(grid, _)| *grid);

		let mut newly_given = SmallVec::<[ChunkKey; 16]>::new();
		let mut regions = SmallVec::<[NonZeroRegion; 8]>::new();
		for group in by_grid.chunk_by(|a, b| a.0 == b.0) {
			let grid = group[0].0;
			newly_given.clear();
			self.given_chunks.entry(grid).or_default().insert_batch_into(group.iter().map(|&(_, key)| key), &mut newly_given);
			if newly_given.is_empty() { continue; }
			regions.clear();
			regions.extend(newly_given.iter().map(|&ChunkKey(chunk)| chunk_region(chunk)));
			self.mark_in_flight_dirty_regions(grid, &regions, tick);
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, _: &mut [Option<GainOwnershipArgs<ChunkData>>]) {}
}

impl gather::ProducingNodeAPI<NodeBoundsParts> for SdfSource {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<NodeBoundsParts>]) {
		for req in requests {
			self.pending_bounds.push((req.stream_id, req.params, req.param_id, req.allowed_tick));
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			self.pending_bounds.retain(|&(_, _, pending_param_id, allowed_tick)| pending_param_id != param_id || !in_cancel_range(allowed_tick, latest, oldest));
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
	mut chunks: simple_api::DataPasser<ChunkData>,
	mut bounds: gather::DataPasser<NodeBoundsParts>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	let pending_bounds = std::mem::take(&mut node.pending_bounds);
	if !pending_bounds.is_empty() {
		let mut pushes: SmallVec<[Option<GatherPushArgs<NodeBoundsParts>>; 8]> = SmallVec::new();
		for &(stream_id, node_id, _, _) in &pending_bounds {
			if let Some(grid) = scene_nodes.entity(node_id)
				&& let Some(binding) = node.binding(grid)
				&& let Some((bounds_min, bounds_max)) = binding.sdf.bounds()
				&& bounds_min.cmplt(bounds_max).all()
				&& let Some(region) = NonZeroRegion::from_min_end(bounds_min.floor().as_ivec3(), bounds_max.ceil().as_ivec3())
			{
				pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: DirtyState::UpToDate,
					data: chunk_aligned(region),
				}));
			}
		}
		if !pushes.is_empty() {
			bounds.push(&mut pushes);
		}
		let finishes: SmallVec<[GatherFinishArgs; 8]> = pending_bounds.iter()
			.map(|&(stream_id, _, _, _)| GatherFinishArgs { source_entity: entity, stream_id })
			.collect();
		bounds.finish(&finishes);
	}

	let mut voxel_pushes: SmallVec<[Option<GatherPushArgs<VoxelData>>; 8]> = SmallVec::new();
	let mut voxel_finishes: SmallVec<[GatherFinishArgs; 8]> = std::mem::take(&mut node.immediate_finishes)
		.into_iter()
		.map(|stream_id| GatherFinishArgs { source_entity: entity, stream_id })
		.collect();
	let mut chunk_passes: SmallVec<[Option<simple_api::StoragePassDataArgs<ChunkData>>; 8]> = SmallVec::new();
	for (params, data) in std::mem::take(&mut node.immediate_chunk_passes) {
		let Some(active) = node.active_chunks.get_mut(&params) else { continue };
		active.delivered = true;
		active.waiting.retain(|&mut w| w > DirtyState::UpToDate);
		chunk_passes.push(Some(simple_api::StoragePassDataArgs {
			fulfiller: entity,
			param_id: active.param_id,
			dirty_state: DirtyState::UpToDate,
			data,
		}));
	}

	for message in node.receiver.try_iter() {
		match message {
			SdfMessage::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxel_pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: stream.dirty_state,
					data: Arc::new(result),
				}));
			}
			SdfMessage::Finished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxel_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
			}
			SdfMessage::Chunk(params, id, data) => {
				if node.chunk_requests.get(&params).is_some_and(|state| state.id == id) {
					node.chunk_requests.remove(&params);
					let Some(active) = node.active_chunks.get_mut(&params) else { continue };
					active.delivered = true;
					active.waiting.retain(|&mut w| w > DirtyState::UpToDate);
					chunk_passes.push(Some(simple_api::StoragePassDataArgs {
						fulfiller: entity,
						param_id: active.param_id,
						dirty_state: DirtyState::UpToDate,
						data,
					}));
				}
			}
		}
	}
	if !voxel_pushes.is_empty() {
		voxels.push(&mut voxel_pushes);
	}
	if !voxel_finishes.is_empty() {
		voxels.finish(&voxel_finishes);
	}
	if !chunk_passes.is_empty() {
		chunks.pass_data(&mut chunk_passes);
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
