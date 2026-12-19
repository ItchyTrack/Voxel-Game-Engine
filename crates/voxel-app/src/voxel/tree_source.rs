use std::sync::{Arc, OnceLock};

use bevy::prelude::*;
use basic_voxel::{BasicVoxel, LodVoxel, downsample_region};
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DirtyState, ParamId, cancel_range::in_cancel_range, simple::{
		api as simple_api,
		ownership::{api::{DynOwnershipFulfillerParams, GainOwnershipArgs, OwnershipFulfillerAPI}, storage::BileRegisterOwnershipFulfiller},
	}, streaming::{api as streaming_api, gather::{self, BileRegisterGather, GatherFinishArgs, GatherPushArgs}},
};
use bile_tiles::{TileIndex, TileKeyMap};
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;
use voxel_data::{
	grid::{Grid, GridId},
	voxels::{VoxelType, Voxels},
};
use bile_math::NonZeroRegion;
use bile_scene::{NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use voxel_physics::{IsStatic, RigidBody, components::VoxelCollider};
use voxel_lightyear::ReplicateVoxels;
use voxel_sources::{ChunkData, ChunkKey, VoxelData, VoxelRequest, VoxelSourcesPlugin, chunk_ownership_tick, edit::GridEditIdManager};
use voxel_tasks::{AsyncPriorityTaskPool, CancellationToken};
use tile_data::{VoxelRegionResult, chunk_aligned, chunk_of, chunk_origin, chunk_region};
use voxel_mass::{GridMassParts, MassDelta, MassError, MassPart, MassProperties, VoxelMass, VoxelMassPlugin, VoxelMassReaders, mass_properties_of_voxels};

const WOOD_COLORS: [[u8; 4]; 3] = [[103, 67, 38, 255], [119, 78, 43, 255], [132, 88, 48, 255]];
const LEAF_COLORS: [[u8; 4]; 4] = [[42, 112, 48, 255], [52, 132, 55, 255], [65, 148, 61, 255], [79, 158, 68, 255]];

#[derive(Clone, Copy, Debug)]
pub struct TreeSettings {
	pub seed: u64,
	pub attraction_points: usize,
	pub canopy_center: Vec3,
	pub canopy_radius: Vec3,
	pub trunk_height: f32,
	pub influence_distance: f32,
	pub kill_distance: f32,
	pub segment_length: f32,
	pub max_iterations: usize,
	pub tip_radius: f32,
	pub pipe_exponent: f32,
	pub leaf_radius: f32,
	pub leaf_pipe_threshold: f32,
}

impl Default for TreeSettings {
	fn default() -> Self {
		Self {
			seed: 0x5eed_7aee,
			attraction_points: 1700,
			canopy_center: Vec3::new(0.0, 70.0, 0.0),
			canopy_radius: Vec3::new(71.0, 49.0, 71.0),
			trunk_height: 5.0,
			influence_distance: 45.0,
			kill_distance: 3.5,
			segment_length: 2.25,
			max_iterations: 1000,
			tip_radius: 0.3,
			pipe_exponent: 2.0,
			leaf_radius: 4.25,
			leaf_pipe_threshold: 3.0,
		}
	}
}

pub struct TreeSourcePlugin {
	pub settings: TreeSettings,
	pub position: Vec3,
}

impl Default for TreeSourcePlugin {
	fn default() -> Self { Self { settings: TreeSettings::default(), position: Vec3::new(0.0, 642.0, -2000.0) } }
}

impl Plugin for TreeSourcePlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<VoxelSourcesPlugin>() {
			app.add_plugins(VoxelSourcesPlugin);
		}
		if !app.is_plugin_added::<VoxelMassPlugin>() {
			app.add_plugins(VoxelMassPlugin::default());
		}
		let grid = Arc::new(OnceLock::new());
		let bounds = estimated_chunk_bounds(self.settings);
		let chunks = Arc::new(generate_tree_chunks(self.settings));
		let mass_readers = app.world().resource::<VoxelMassReaders>();
		let mut ordered_chunks: Vec<_> = chunks.iter().map(|(ChunkKey(chunk), voxels)| (chunk, voxels)).collect();
		ordered_chunks.sort_by_key(|(chunk, _)| (chunk.z, chunk.y, chunk.x));
		let chunk_masses: Vec<_> = ordered_chunks.iter().map(|(chunk, voxels)| {
			mass_properties_of_voxels(mass_readers, voxels, chunk_origin(*chunk)).unwrap_or(MassProperties::ZERO)
		}).collect();
		let mass = MassProperties::sum(chunk_masses);
		app.world_mut().spawn((
			Name::new("TreeSource"),
			TreeSource::new(grid.clone(), bounds, chunks, mass),
		));
		app.register_producer_gather::<VoxelData, TreeSource>()
			.register_producer_gather::<NodeBoundsParts, TreeSource>()
			.register_producer_gather::<GridMassParts, TreeSource>()
			.register_ownership_fulfiller::<ChunkData, TreeSource>()
			.insert_resource(TreeGrid { grid, position: self.position })
			.add_systems(Startup, spawn_tree)
			.add_systems(BileDataSchedule, (
				dirty_tree_source.in_set(BileDataSystemSet::PropagateDirty),
				pass_tree_data.in_set(BileDataSystemSet::PassData),
			));
	}
}

#[derive(Resource, Clone)]
struct TreeGrid {
	grid: Arc<OnceLock<GridId>>,
	position: Vec3,
}

enum TreeMessage {
	Voxels(streaming_api::StreamId, VoxelRegionResult),
	Finished(streaming_api::StreamId),
}

struct TreeFinishGuard {
	stream_id: streaming_api::StreamId,
	sender: Sender<TreeMessage>,
}

impl Drop for TreeFinishGuard {
	fn drop(&mut self) {
		let _ = self.sender.send(TreeMessage::Finished(self.stream_id));
	}
}

struct TreeStream {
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

#[derive(Component)]
struct TreeSource {
	given_chunks: FxHashSet<IVec3>,
	grid: Arc<OnceLock<GridId>>,
	bounds: NonZeroRegion,
	chunks: Arc<TileKeyMap<Voxels, ChunkKey>>,
	mass: MassProperties,
	sender: Sender<TreeMessage>,
	receiver: Receiver<TreeMessage>,
	streams: FxHashMap<streaming_api::StreamId, TreeStream>,
	voxel_param_ids: FxHashMap<VoxelRequest, ParamId>,
	voxel_by_param: FxHashMap<ParamId, (VoxelRequest, SmallVec<[streaming_api::StreamId; 1]>)>,
	requests: TileIndex<VoxelRequest>,
	immediate_finishes: Vec<streaming_api::StreamId>,
	active_chunks: FxHashMap<(GridId, IVec3), ChunkActiveState>,
	chunk_by_param: FxHashMap<ParamId, (GridId, IVec3)>,
	immediate_chunk_passes: Vec<((GridId, IVec3), DirtyState, Option<Arc<Voxels>>)>,
	pending_mass_transfers: FxHashSet<(GridId, IVec3)>,
	pending_mass_removals: Vec<(GridId, MassProperties)>,
	pending_bounds: Vec<(streaming_api::StreamId, SceneNodeId, ParamId, DirtyState)>,
	active_mass: FxHashMap<GridId, (ParamId, SmallVec<[(streaming_api::StreamId, DirtyState); 1]>)>,
	mass_by_param: FxHashMap<ParamId, GridId>,
	pending_mass: Vec<(streaming_api::StreamId, GridId)>,
	given_away_mass: MassProperties,
}

impl TreeSource {
	fn new(
		grid: Arc<OnceLock<GridId>>,
		bounds: NonZeroRegion,
		chunks: Arc<TileKeyMap<Voxels, ChunkKey>>,
		mass: MassProperties,
	) -> Self {
		let (sender, receiver) = crossbeam_channel::unbounded();
		Self {
			given_chunks: FxHashSet::default(),
			grid,
			bounds,
			chunks,
			mass,
			sender,
			receiver,
			streams: FxHashMap::default(),
			voxel_param_ids: FxHashMap::default(),
			voxel_by_param: FxHashMap::default(),
			requests: TileIndex::default(),
			immediate_finishes: Vec::new(),
			active_chunks: FxHashMap::default(),
			chunk_by_param: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			pending_mass_transfers: FxHashSet::default(),
			pending_mass_removals: Vec::new(),
			pending_bounds: Vec::new(),
			active_mass: FxHashMap::default(),
			mass_by_param: FxHashMap::default(),
			pending_mass: Vec::new(),
			given_away_mass: MassProperties::ZERO,
		}
	}

	fn is_mine(&self, grid: GridId) -> bool { self.grid.get() == Some(&grid) }

	fn mark_in_flight_dirty_regions(&mut self, grid: GridId, regions: &[NonZeroRegion], tick: u64) {
		if !self.is_mine(grid) { return; }
		let Self { requests, voxel_param_ids, voxel_by_param, streams, .. } = self;
		requests.for_each_overlapping_any(regions, |request| {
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

impl gather::ProducingNodeAPI<VoxelData> for TreeSource {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<VoxelData>]) {
		let mut added_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
		for req in requests {
			let stream_id = req.stream_id;
			let param_id = req.param_id;
			let params = req.params;
			if !self.is_mine(params.grid) {
				self.immediate_finishes.push(stream_id);
				continue;
			}
			let cancellation = CancellationToken::new();
			self.streams.insert(stream_id, TreeStream {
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

			let guard = TreeFinishGuard { stream_id, sender: self.sender.clone() };
			let Some(overlap) = params.area.intersection(self.bounds) else { continue; };
			let mut owned_chunks = Vec::new();
			self.chunks.for_each_overlapping(overlap, |ChunkKey(chunk)| {
				if !self.given_chunks.contains(&chunk) {
					owned_chunks.push(chunk);
				}
			});
			if owned_chunks.is_empty() { continue; }
			let (region, lod, voxel_type) = (params.area, params.lod, params.voxel_type);

			let use_raw = match voxel_type {
				Some(id) if id == BasicVoxel::TYPE_INFO.id && lod == 0 => true,
				Some(id) if id == LodVoxel::TYPE_INFO.id => false,
				_ => lod == 0,
			};

			let chunks = self.chunks.clone();
			AsyncPriorityTaskPool::get().spawn(1.0, async move {
				let _guard = guard;
				let _span = bevy::log::info_span!("TreeSource build").entered();
				let voxels = if use_raw {
					let mut merged: Option<Voxels> = None;
					for &chunk in &owned_chunks {
						if cancellation.is_cancelled() { break; }
						if let Some(part) = chunks.get(ChunkKey(chunk)) {
							let offset = chunk_origin(chunk) - region.min();
							merged.get_or_insert_with(Voxels::new::<BasicVoxel>).merge_from(part, offset);
						}
					}
					merged
				} else {
					// Skipping the fetch keeps the hole exact at every LOD, unlike punching the result.
					downsample_region(
						region,
						lod as f32,
						owned_chunks.iter().filter_map(|&chunk| Some((chunk, chunks.get(ChunkKey(chunk))?))),
					)
				};
				if !cancellation.is_cancelled()
					&& let Some(voxels) = voxels.filter(|voxels| !voxels.is_empty())
				{
					let _ = _guard.sender.send(TreeMessage::Voxels(stream_id, VoxelRegionResult { area: region, lod, voxels }));
				}
			});
		}
		if !added_requests.is_empty() {
			self.requests.insert_batch(added_requests);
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
			self.requests.remove_batch(removed_requests);
		}
	}
}

impl simple_api::SimpleFulfillerAPI<ChunkData> for TreeSource {
	fn cost(&self, requests: &[simple_api::CostArgs<'_, ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		requests.iter().map(|request| {
			let &(grid, chunk) = request.params;
			(self.is_mine(grid) && !self.given_chunks.contains(&chunk)).then_some(1.0)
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
			let voxels = self.is_mine(grid)
				.then(|| self.chunks.get(ChunkKey(chunk)).cloned().map(Arc::new))
				.flatten();
			self.immediate_chunk_passes.push(((grid, chunk), DirtyState::UpToDate, voxels));
		}
	}

	fn cancel(&mut self, cancels: &[simple_api::CancelArgs]) {
		for &simple_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some(&key) = self.chunk_by_param.get(&param_id) else { continue };
			self.immediate_chunk_passes.retain(|&(pending, dirty_state, _)| pending != key || !in_cancel_range(dirty_state, latest, oldest));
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

impl OwnershipFulfillerAPI<ChunkData> for TreeSource {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, params: &[&(GridId, IVec3)]) {
		let tick = chunk_ownership_tick(ownership_params);
		let mut lost_regions: SmallVec<[(GridId, NonZeroRegion); 8]> = SmallVec::new();
		for &&(grid, chunk) in params {
			if self.is_mine(grid) && self.given_chunks.insert(chunk) {
				self.pending_mass_transfers.insert((grid, chunk));
				lost_regions.push((grid, chunk_region(chunk)));
			}
		}
		if lost_regions.is_empty() { return; }
		lost_regions.sort_by_key(|(grid, _)| *grid);
		let mut regions: SmallVec<[NonZeroRegion; 8]> = SmallVec::new();
		for chunk in lost_regions.chunk_by(|a, b| a.0 == b.0) {
			let grid = chunk[0].0;
			regions.clear();
			regions.extend(chunk.iter().map(|&(_, region)| region));
			self.mark_in_flight_dirty_regions(grid, &regions, tick);
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, _: &mut [Option<GainOwnershipArgs<ChunkData>>]) {}
}

impl gather::ProducingNodeAPI<NodeBoundsParts> for TreeSource {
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

impl gather::ProducingNodeAPI<GridMassParts> for TreeSource {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<GridMassParts>]) {
		for req in requests {
			self.mass_by_param.insert(req.param_id, req.params);
			self.active_mass.entry(req.params)
				.or_insert_with(|| (req.param_id, SmallVec::new()))
				.1.push((req.stream_id, req.allowed_tick));
			self.pending_mass.push((req.stream_id, req.params));
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some(&grid) = self.mass_by_param.get(&param_id) else { continue };
			if let Some((_, streams)) = self.active_mass.get_mut(&grid) {
				streams.retain(|&mut (stream_id, allowed_tick)| {
					let cancel = in_cancel_range(allowed_tick, latest, oldest);
					if cancel {
						self.pending_mass.retain(|&(pending_stream, _)| pending_stream != stream_id);
					}
					!cancel
				});
				if streams.is_empty() {
					self.active_mass.remove(&grid);
					self.mass_by_param.remove(&param_id);
				}
			}
		}
	}
}

fn dirty_tree_source(
	mut node: Single<&mut TreeSource>,
	mut mass: gather::DataDirtier<GridMassParts>,
) {
	let node = &mut *node;
	let mass_tick = mass.current_tick();
	let pending = std::mem::take(&mut node.pending_mass_removals);
	if pending.is_empty() { return; }
	let mass_dirties: SmallVec<[(ParamId, MassDelta); 8]> = pending.into_iter()
		.filter_map(|(grid, removed)| {
			if !node.is_mine(grid) { return None; }
			let &(param_id, _) = node.active_mass.get(&grid)?;
			Some((param_id, MassDelta { removed, ..default() }))
		})
		.collect();
	if !mass_dirties.is_empty() {
		let dirtied: SmallVec<[streaming_api::DirtyDataArgs<'_, GridMassParts>; 8]> = mass_dirties.iter()
			.map(|(param_id, delta)| streaming_api::DirtyDataArgs { param_id: *param_id, last_clean_tick: mass_tick, diff: Some(delta) })
			.collect();
		mass.mark_dirty(&dirtied);
	}
}

fn pass_tree_data(
	node: Single<(Entity, &mut TreeSource)>,
	scene_nodes: Res<SceneNodeIndex>,
	readers: Res<VoxelMassReaders>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut chunks: simple_api::DataPasser<ChunkData>,
	mut bounds: gather::DataPasser<NodeBoundsParts>,
	mut mass: gather::DataPasser<GridMassParts>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	let pending_bounds = std::mem::take(&mut node.pending_bounds);
	if !pending_bounds.is_empty() {
		let mut pushes: SmallVec<[Option<GatherPushArgs<NodeBoundsParts>>; 8]> = SmallVec::new();
		for &(stream_id, node_id, _, _) in &pending_bounds {
			if scene_nodes.entity(node_id).is_some_and(|grid| node.is_mine(grid)) {
				pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: DirtyState::UpToDate,
					data: node.bounds,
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

	let pending_mass = std::mem::take(&mut node.pending_mass);
	if !pending_mass.is_empty() {
		let mut pushes: SmallVec<[Option<GatherPushArgs<GridMassParts>>; 8]> = SmallVec::new();
		for &(stream_id, grid) in &pending_mass {
			if node.is_mine(grid) {
				let properties = node.mass.replaced([(node.given_away_mass, MassProperties::ZERO)]);
				pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: DirtyState::UpToDate,
					data: MassPart { properties, error: MassError::ZERO },
				}));
			}
		}
		if !pushes.is_empty() {
			mass.push(&mut pushes);
		}
		let finishes: SmallVec<[GatherFinishArgs; 8]> = pending_mass.iter()
			.map(|&(stream_id, _)| GatherFinishArgs { source_entity: entity, stream_id })
			.collect();
		mass.finish(&finishes);
	}

	let mut voxel_pushes: SmallVec<[Option<GatherPushArgs<VoxelData>>; 8]> = SmallVec::new();
	let mut voxel_finishes: SmallVec<[GatherFinishArgs; 8]> = std::mem::take(&mut node.immediate_finishes)
		.into_iter()
		.map(|stream_id| GatherFinishArgs { source_entity: entity, stream_id })
		.collect();
	let mut chunk_passes: SmallVec<[Option<simple_api::StoragePassDataArgs<ChunkData>>; 8]> = SmallVec::new();
	for (params, dirty_state, data) in std::mem::take(&mut node.immediate_chunk_passes) {
		if node.pending_mass_transfers.remove(&params)
			&& let Some(voxels) = &data
		{
			let removed = mass_properties_of_voxels(&readers, voxels, chunk_origin(params.1)).unwrap_or(MassProperties::ZERO);
			node.given_away_mass = node.given_away_mass.add(removed);
			node.pending_mass_removals.push((params.0, removed));
		}
		let Some(active) = node.active_chunks.get_mut(&params) else { continue };
		active.delivered = true;
		active.waiting.retain(|&mut w| w > dirty_state);
		chunk_passes.push(Some(simple_api::StoragePassDataArgs {
			fulfiller: entity,
			param_id: active.param_id,
			dirty_state,
			data,
		}));
	}
	for message in node.receiver.try_iter() {
		match message {
			TreeMessage::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxel_pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: stream.dirty_state,
					data: Arc::new(result),
				}));
			}
			TreeMessage::Finished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxel_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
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

fn spawn_tree(mut commands: Commands, tree: Res<TreeGrid>) {
	let body = commands.spawn((RigidBody, IsStatic, Transform::from_translation(tree.position))).id();

	let grid = commands.spawn((Transform::IDENTITY, SceneNodeId::new(), Grid::new::<BasicVoxel>(), GridEditIdManager::default(), ReplicateVoxels, VoxelCollider, VoxelMass)).id();
	let _ = tree.grid.set(grid);
	commands.entity(body).add_child(grid);
}

#[derive(Clone, Copy, Debug)]
struct BranchNode {
	position: Vec3,
	parent: Option<usize>,
}

#[derive(Clone, Copy, Debug)]
struct BranchSegment {
	start: Vec3,
	end: Vec3,
	radius: f32,
}

struct TreeModel {
	branches: Vec<BranchSegment>,
	leaves: Vec<Vec3>,
	settings: TreeSettings,
}

fn estimated_chunk_bounds(settings: TreeSettings) -> NonZeroRegion {
	let segment_length = settings.segment_length.abs();
	let influence_distance = settings.influence_distance.abs();
	let canopy_radius = settings.canopy_radius.abs();
	let growth_padding = Vec3::splat(influence_distance + segment_length);
	let canopy_min = settings.canopy_center - canopy_radius - growth_padding;
	let canopy_max = settings.canopy_center + canopy_radius + growth_padding;

	let trunk_segments = (settings.trunk_height / settings.segment_length).ceil().max(0.0) as usize;
	let trunk_end = Vec3::Y * (trunk_segments as f32 * settings.segment_length);
	let tree_min = canopy_min.min(Vec3::ZERO).min(trunk_end);
	let tree_max = canopy_max.max(Vec3::ZERO).max(trunk_end);

	let estimated_pipe_radius = pipe_radius(settings.attraction_points.max(1) as f32, settings);
	let raster_padding = estimated_pipe_radius.max(settings.leaf_radius.abs()).max(1.0) + 2.0;
	let voxel_min = (tree_min - Vec3::splat(raster_padding)).floor().as_ivec3();
	let voxel_max = (tree_max + Vec3::splat(raster_padding)).ceil().as_ivec3();
	chunk_aligned(NonZeroRegion::from_min_max(voxel_min, voxel_max).unwrap())
}

fn build_tree_model(settings: TreeSettings) -> TreeModel {
	let nodes = grow_branches(settings);
	let (child_counts, pipe_areas) = branch_pipe_areas(&nodes);
	let mut branches = Vec::with_capacity(nodes.len().saturating_sub(1));

	for (index, node) in nodes.iter().enumerate().skip(1) {
		let Some(parent) = node.parent else { continue };
		branches.push(BranchSegment { start: nodes[parent].position, end: node.position, radius: pipe_radius(pipe_areas[index], settings) });
	}

	let leaf_floor = settings.canopy_center.y - settings.canopy_radius.y * 0.75;
	let leaves = nodes
		.iter()
		.enumerate()
		.filter_map(|(index, node)| {
			let is_leafy_branch = pipe_areas[index] <= settings.leaf_pipe_threshold;
			(node.position.y >= leaf_floor && (is_leafy_branch || child_counts[index] == 0)).then_some(node.position)
		})
		.collect::<Vec<_>>();

	TreeModel { branches, leaves, settings }
}

fn generate_tree_chunks(settings: TreeSettings) -> TileKeyMap<Voxels, ChunkKey> {
	let mut points_by_chunk = FxHashMap::<IVec3, Vec<(UVec3, BasicVoxel)>>::default();
	for (position, voxel) in generate_tree_voxels(settings) {
		let chunk = chunk_of(position);
		points_by_chunk.entry(chunk).or_default().push(((position - chunk_origin(chunk)).as_uvec3(), voxel));
	}
	let mut out = TileKeyMap::default();
	out.insert_batch(points_by_chunk.into_iter().map(|(chunk, points)| {
		let refs: Vec<_> = points.iter().map(|(position, voxel)| (*position, voxel.get_ref())).collect();
		let mut voxels = Voxels::new::<BasicVoxel>();
		voxels.add_voxels(&refs);
		(ChunkKey(chunk), voxels)
	}));
	out
}

fn generate_tree_voxels(settings: TreeSettings) -> FxHashMap<IVec3, BasicVoxel> {
	rasterize_tree_voxels(&build_tree_model(settings))
}

fn rasterize_tree_voxels(model: &TreeModel) -> FxHashMap<IVec3, BasicVoxel> {
	let mut voxels = FxHashMap::default();
	for branch in &model.branches {
		rasterize_segment(&mut voxels, branch.start, branch.end, branch.radius);
	}
	for &center in &model.leaves {
		rasterize_leaves(&mut voxels, center, model.settings.leaf_radius, model.settings.seed);
	}
	voxels
}

fn branch_pipe_areas(nodes: &[BranchNode]) -> (Vec<usize>, Vec<f32>) {
	let mut child_counts = vec![0usize; nodes.len()];
	for node in nodes.iter().skip(1) {
		if let Some(parent) = node.parent {
			child_counts[parent] += 1;
		}
	}

	let mut areas: Vec<f32> = child_counts.iter().map(|&children| if children == 0 { 1.0 } else { 0.0 }).collect();
	for index in (1..nodes.len()).rev() {
		if let Some(parent) = nodes[index].parent {
			areas[parent] += areas[index];
		}
	}
	(child_counts, areas)
}

fn pipe_radius(area: f32, settings: TreeSettings) -> f32 { settings.tip_radius * area.max(1.0).powf(1.0 / settings.pipe_exponent.max(0.1)) }

fn grow_branches(settings: TreeSettings) -> Vec<BranchNode> {
	let mut rng = SmallRng::new(settings.seed);
	let mut attractors = Vec::with_capacity(settings.attraction_points);
	while attractors.len() < settings.attraction_points {
		let point = Vec3::new(rng.signed(), rng.signed(), rng.signed());
		if point.length_squared() <= 1.0 {
			attractors.push(settings.canopy_center + point * settings.canopy_radius);
		}
	}

	let trunk_segments = (settings.trunk_height / settings.segment_length).ceil() as usize;
	let mut nodes = Vec::with_capacity(settings.attraction_points * 2);
	for segment in 0..=trunk_segments {
		nodes.push(BranchNode { position: Vec3::Y * (segment as f32 * settings.segment_length), parent: segment.checked_sub(1) });
	}

	let influence_squared = settings.influence_distance.powi(2);
	let kill_squared = settings.kill_distance.powi(2);
	for _ in 0..settings.max_iterations {
		attractors.retain(|attractor| nodes.iter().all(|node| node.position.distance_squared(*attractor) > kill_squared));
		if attractors.is_empty() {
			break;
		}

		let node_count = nodes.len();
		let mut directions = vec![Vec3::ZERO; node_count];
		let mut influences = vec![0u32; node_count];
		for attractor in &attractors {
			let nearest = nodes
				.iter()
				.enumerate()
				.map(|(index, node)| (index, node.position.distance_squared(*attractor)))
				.filter(|(_, distance)| *distance <= influence_squared)
				.min_by(|a, b| a.1.total_cmp(&b.1));
			let Some((index, _)) = nearest else { continue };
			directions[index] += (*attractor - nodes[index].position).normalize_or_zero();
			influences[index] += 1;
		}

		let mut additions = Vec::new();
		for index in 0..node_count {
			if influences[index] == 0 {
				continue;
			}
			let incoming = nodes[index].parent.map(|parent| (nodes[index].position - nodes[parent].position).normalize_or_zero()).unwrap_or(Vec3::Y);
			let direction = (directions[index] / influences[index] as f32 + incoming * 0.3 + Vec3::Y * 0.08).normalize_or_zero();
			let position = nodes[index].position + direction * settings.segment_length;
			let too_close = nodes
				.iter()
				.chain(additions.iter())
				.any(|other: &BranchNode| other.position.distance_squared(position) < (settings.segment_length * 0.55).powi(2));
			if !too_close {
				additions.push(BranchNode { position, parent: Some(index) });
			}
		}
		if additions.is_empty() {
			break;
		}
		nodes.extend(additions);
	}

	nodes
}

fn rasterize_segment(voxels: &mut FxHashMap<IVec3, BasicVoxel>, start: Vec3, end: Vec3, radius: f32) {
	let delta = end - start;
	let steps = (delta.length() * 2.0).ceil().max(1.0) as usize;
	for step in 0..=steps {
		let center = start.lerp(end, step as f32 / steps as f32);
		rasterize_sphere(voxels, center, radius.max(1.0), |position| BasicVoxel {
			color: WOOD_COLORS[(point_hash(position, 0) % WOOD_COLORS.len() as u64) as usize],
			mass: 100,
		});
	}
}

fn rasterize_leaves(voxels: &mut FxHashMap<IVec3, BasicVoxel>, center: Vec3, radius: f32, seed: u64) {
	let extent = radius.ceil() as i32;
	let center_voxel = center.round().as_ivec3();
	for z in -extent..=extent {
		for y in -extent..=extent {
			for x in -extent..=extent {
				let position = center_voxel + IVec3::new(x, y, z);
				let distance = position.as_vec3().distance(center);
				if distance > radius {
					continue;
				}
				let hash = point_hash(position, seed);
				if distance > radius - 1.0 && hash.is_multiple_of(5) {
					continue;
				}
				voxels.entry(position).or_insert(BasicVoxel { color: LEAF_COLORS[(hash % LEAF_COLORS.len() as u64) as usize], mass: 10 });
			}
		}
	}
}

fn rasterize_sphere(voxels: &mut FxHashMap<IVec3, BasicVoxel>, center: Vec3, radius: f32, voxel: impl Fn(IVec3) -> BasicVoxel) {
	let extent = radius.ceil() as i32;
	let center_voxel = center.round().as_ivec3();
	for z in -extent..=extent {
		for y in -extent..=extent {
			for x in -extent..=extent {
				let position = center_voxel + IVec3::new(x, y, z);
				if position.as_vec3().distance_squared(center) <= radius * radius {
					voxels.insert(position, voxel(position));
				}
			}
		}
	}
}

fn point_hash(point: IVec3, seed: u64) -> u64 {
	let mut hash = seed
		^ (point.x as u32 as u64).wrapping_mul(0x9e37_79b1)
		^ (point.y as u32 as u64).wrapping_mul(0x85eb_ca77)
		^ (point.z as u32 as u64).wrapping_mul(0xc2b2_ae3d);
	hash ^= hash >> 30;
	hash = hash.wrapping_mul(0xbf58_476d_1ce4_e5b9);
	hash ^= hash >> 27;
	hash = hash.wrapping_mul(0x94d0_49bb_1331_11eb);
	hash ^ (hash >> 31)
}

struct SmallRng(u64);

impl SmallRng {
	fn new(seed: u64) -> Self { Self(seed.max(1)) }

	fn next_u32(&mut self) -> u32 {
		let mut value = self.0;
		value ^= value << 13;
		value ^= value >> 7;
		value ^= value << 17;
		self.0 = value;
		(value >> 32) as u32
	}

	fn signed(&mut self) -> f32 { self.next_u32() as f32 / u32::MAX as f32 * 2.0 - 1.0 }
}
