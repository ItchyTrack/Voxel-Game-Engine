use std::collections::HashMap;
use std::sync::{Arc, OnceLock};

use bevy::prelude::*;
use basic_voxel::{BasicVoxel, LodVoxel};
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DirtyState, ParamId,
	cancel_range::in_cancel_range,
	simple::{
		api as simple_api,
		ownership::{
			api::{DynOwnershipFulfillerParams, GainOwnershipArgs, OwnershipFulfillerAPI},
			storage::BileRegisterOwnershipFulfiller,
		},
	},
	streaming::{api as streaming_api, gather::{self, BileRegisterGather, GatherFinishArgs, GatherPushArgs}},
};
use bile_math::NonZeroRegion;
use bile_scene::{NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use bile_tiles::{TileIndex, TileKeySet};
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;
use tile_data::{VoxelRegionResult, chunk_of, chunk_region};
use voxel_data::voxels::{VoxelType, Voxels};
use voxel_data::grid::{Grid, GridId};
use voxel_physics::{components::VoxelCollider, IsStatic, RigidBody};
use voxel_lightyear::ReplicateVoxels;
use voxel_mass::{GridMassParts, MassDelta, MassError, MassPart, MassProperties, VoxelMass, VoxelMassPlugin};
use voxel_sources::{ChunkData, VoxelData, VoxelRequest, VoxelSourcesPlugin, chunk_ownership_tick, edit::GridEditIdManager};
use voxel_tasks::{AsyncPriorityTaskPool, CancellationToken};

use super::generation::{build_planet_region, planet_lod_voxel, planet_mass_properties, planet_region_mass_properties, planet_voxel};
use super::tiles::planet_tiles;

pub struct ProceduralPlanetPlugin;

impl Plugin for ProceduralPlanetPlugin {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<VoxelSourcesPlugin>() {
			app.add_plugins(VoxelSourcesPlugin);
		}
		if !app.is_plugin_added::<VoxelMassPlugin>() {
			app.add_plugins(VoxelMassPlugin::default());
		}
		let _ = planet_tiles();
		let grids = Arc::new(OnceLock::new());
		app.world_mut().spawn((
			Name::new("ProceduralPlanetSource"),
			ProceduralPlanetSource::new(grids.clone()),
		));
		app.register_producer_gather::<VoxelData, ProceduralPlanetSource>()
			.register_producer_gather::<NodeBoundsParts, ProceduralPlanetSource>()
			.register_producer_gather::<GridMassParts, ProceduralPlanetSource>()
			.register_ownership_fulfiller::<ChunkData, ProceduralPlanetSource>()
			.insert_resource(PlanetGridMap { grids })
			.add_systems(Startup, spawn_planet)
			.add_systems(BileDataSchedule, (
				dirty_planet_source.in_set(BileDataSystemSet::PropagateDirty),
				pass_planet_data.in_set(BileDataSystemSet::PassData),
			));
	}
}

#[derive(Resource, Clone)]
struct PlanetGridMap {
	grids: Arc<OnceLock<HashMap<GridId, usize>>>,
}

enum PlanetMessage {
	Voxels(streaming_api::StreamId, VoxelRegionResult),
	Finished(streaming_api::StreamId),
	Chunk((GridId, IVec3), u64, Option<Arc<Voxels>>),
	Mass(streaming_api::StreamId, usize, MassProperties),
}

struct PlanetChunkRequest {
	id: u64,
	allowed_ticks: Vec<DirtyState>,
	cancellation: CancellationToken,
}

struct PlanetFinishGuard {
	stream_id: streaming_api::StreamId,
	sender: Sender<PlanetMessage>,
}

impl Drop for PlanetFinishGuard {
	fn drop(&mut self) {
		let _ = self.sender.send(PlanetMessage::Finished(self.stream_id));
	}
}

struct PlanetStream {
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

struct PlanetMassStream {
	grid: GridId,
	allowed_tick: DirtyState,
	cancellation: CancellationToken,
}

#[derive(Component)]
struct ProceduralPlanetSource {
	negative_areas: FxHashMap<GridId, TileKeySet<NonZeroRegion>>,
	next_chunk_request_id: u64,
	chunk_requests: FxHashMap<(GridId, IVec3), PlanetChunkRequest>,
	active_chunks: FxHashMap<(GridId, IVec3), ChunkActiveState>,
	chunk_by_param: FxHashMap<ParamId, (GridId, IVec3)>,
	immediate_chunk_passes: Vec<((GridId, IVec3), Option<Arc<Voxels>>)>,
	grids: Arc<OnceLock<HashMap<GridId, usize>>>,
	sender: Sender<PlanetMessage>,
	receiver: Receiver<PlanetMessage>,
	streams: FxHashMap<streaming_api::StreamId, PlanetStream>,
	voxel_param_ids: FxHashMap<VoxelRequest, ParamId>,
	voxel_by_param: FxHashMap<ParamId, (VoxelRequest, SmallVec<[streaming_api::StreamId; 1]>)>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<streaming_api::StreamId>,
	pending_mass_transfers: FxHashSet<(GridId, IVec3)>,
	pending_mass_removals: Vec<(GridId, MassProperties)>,
	pending_bounds: Vec<(streaming_api::StreamId, SceneNodeId, ParamId, DirtyState)>,
	mass_streams: FxHashMap<streaming_api::StreamId, PlanetMassStream>,
	mass_by_grid: FxHashMap<GridId, FxHashSet<streaming_api::StreamId>>,
	active_mass: FxHashMap<GridId, (ParamId, SmallVec<[(streaming_api::StreamId, DirtyState); 1]>)>,
	mass_by_param: FxHashMap<ParamId, GridId>,
	immediate_mass_passes: Vec<(streaming_api::StreamId, GridId, DirtyState, Option<MassProperties>)>,
	tile_masses: FxHashMap<usize, MassProperties>,
	given_away_mass: HashMap<GridId, MassProperties>,
}

impl ProceduralPlanetSource {
	fn new(grids: Arc<OnceLock<HashMap<GridId, usize>>>) -> Self {
		let (sender, receiver) = crossbeam_channel::unbounded();
		Self {
			negative_areas: FxHashMap::default(),
			next_chunk_request_id: 0,
			chunk_requests: FxHashMap::default(),
			active_chunks: FxHashMap::default(),
			chunk_by_param: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			grids,
			sender,
			receiver,
			streams: FxHashMap::default(),
			voxel_param_ids: FxHashMap::default(),
			voxel_by_param: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			pending_mass_transfers: FxHashSet::default(),
			pending_mass_removals: Vec::new(),
			pending_bounds: Vec::new(),
			mass_streams: FxHashMap::default(),
			mass_by_grid: FxHashMap::default(),
			active_mass: FxHashMap::default(),
			mass_by_param: FxHashMap::default(),
			immediate_mass_passes: Vec::new(),
			tile_masses: FxHashMap::default(),
			given_away_mass: HashMap::new(),
		}
	}

	fn tile_index(&self, grid_id: GridId) -> Option<usize> {
		self.grids.get()?.get(&grid_id).copied()
	}

	fn serves(&self, grid: GridId) -> bool {
		self.tile_index(grid).is_some_and(|tile_index| planet_tiles().get(tile_index).is_some())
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

	fn remove_mass_stream(&mut self, stream_id: streaming_api::StreamId) -> Option<PlanetMassStream> {
		let stream = self.mass_streams.remove(&stream_id)?;
		stream.cancellation.cancel();
		if let Some(streams) = self.mass_by_grid.get_mut(&stream.grid) {
			streams.remove(&stream_id);
			if streams.is_empty() { self.mass_by_grid.remove(&stream.grid); }
		}
		Some(stream)
	}
}

impl gather::ProducingNodeAPI<VoxelData> for ProceduralPlanetSource {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<VoxelData>]) {
		let mut added_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
		for req in requests {
			let stream_id = req.stream_id;
			let param_id = req.param_id;
			let params = req.params;
			let Some(tile_index) = self.tile_index(params.grid) else {
				self.immediate_finishes.push(stream_id);
				continue;
			};
			let Some(tile) = planet_tiles().get(tile_index) else {
				self.immediate_finishes.push(stream_id);
				continue;
			};
			let cancellation = CancellationToken::new();
			self.streams.insert(stream_id, PlanetStream {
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

			let guard = PlanetFinishGuard { stream_id, sender: self.sender.clone() };
			let Some(active_region) = params.area.intersection(tile.bounds) else { continue; };
			let mut negative_areas = Vec::new();
			if let Some(areas) = self.negative_areas.get(&params.grid) {
				areas.for_each_overlapping(active_region, |area| negative_areas.push(area));
			}
			if negative_areas.iter().any(|neg| neg.contains_region(active_region)) {
				continue;
			}
			let (region, lod, voxel_type) = (params.area, params.lod, params.voxel_type);

			let use_basic_voxel = match voxel_type {
				Some(id) if id == BasicVoxel::TYPE_INFO.id && lod == 0 => true,
				Some(id) if id == LodVoxel::TYPE_INFO.id => false,
				_ => lod == 0,
			};

			AsyncPriorityTaskPool::get().spawn(1.0, async move {
				let _guard = guard;
				let _span = bevy::log::info_span!("PlanetSource build").entered();
				let voxels = if use_basic_voxel {
					build_planet_region(tile_index, region, lod, &negative_areas, &cancellation, planet_voxel)
				} else {
					build_planet_region(tile_index, region, lod, &negative_areas, &cancellation, planet_lod_voxel)
				};
				if !cancellation.is_cancelled() && let Some(voxels) = voxels {
					let _ = _guard.sender.send(PlanetMessage::Voxels(stream_id, VoxelRegionResult { area: region, lod, voxels }));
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

impl simple_api::SimpleFulfillerAPI<ChunkData> for ProceduralPlanetSource {
	fn cost(&self, requests: &[simple_api::CostArgs<'_, ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		requests.iter().map(|request| {
			let &(grid, chunk) = request.params;
			(self.serves(grid) && self.negative_areas.get(&grid).is_none_or(|areas| !areas.contains(chunk_region(chunk)))).then_some(1.0)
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
			let Some(tile_index) = self.tile_index(grid) else {
				self.immediate_chunk_passes.push(((grid, chunk), None));
				continue;
			};
			let chunk_area = chunk_region(chunk);
			let Some(_) = planet_tiles().get(tile_index).filter(|tile| tile.bounds.intersects(chunk_area)) else {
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
			self.chunk_requests.insert((grid, chunk), PlanetChunkRequest {
				id,
				allowed_ticks: vec![allowed_tick],
				cancellation: cancellation.clone(),
			});
			AsyncPriorityTaskPool::get().spawn(1.0, async move {
				let _span = bevy::log::info_span!("PlanetSource chunk build").entered();
				if cancellation.is_cancelled() { return; }
				let voxels = build_planet_region(tile_index, chunk_area, 0, &[], &cancellation, planet_voxel).map(Arc::new);
				if !cancellation.is_cancelled() {
					let _ = sender.send(PlanetMessage::Chunk((grid, chunk), id, voxels));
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

impl OwnershipFulfillerAPI<ChunkData> for ProceduralPlanetSource {
	fn lose_ownership(&mut self, ownership_params: &mut DynOwnershipFulfillerParams<ChunkData>, params: &[&(GridId, IVec3)]) {
		let tick = chunk_ownership_tick(ownership_params);
		let mut by_grid = SmallVec::<[(GridId, NonZeroRegion); 8]>::new();
		by_grid.extend(params.iter().map(|&&(grid, chunk)| (grid, chunk_region(chunk))));
		if by_grid.is_empty() { return; }
		by_grid.sort_by_key(|(grid, _)| *grid);

		let mut newly_lost = SmallVec::<[NonZeroRegion; 16]>::new();
		for group in by_grid.chunk_by(|a, b| a.0 == b.0) {
			let grid = group[0].0;
			if !self.serves(grid) { continue; }
			newly_lost.clear();
			self.negative_areas.entry(grid).or_default().insert_batch_into(group.iter().map(|&(_, area)| area), &mut newly_lost);
			if newly_lost.is_empty() { continue; }
			for &area in &newly_lost {
				self.pending_mass_transfers.insert((grid, chunk_of(area.min())));
			}
			self.mark_in_flight_dirty_regions(grid, &newly_lost, tick);
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, _: &mut [Option<GainOwnershipArgs<ChunkData>>]) {}
}

impl gather::ProducingNodeAPI<NodeBoundsParts> for ProceduralPlanetSource {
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

impl gather::ProducingNodeAPI<GridMassParts> for ProceduralPlanetSource {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<GridMassParts>]) {
		for req in requests {
			let stream_id = req.stream_id;
			let param_id = req.param_id;
			let grid = req.params;
			self.mass_by_param.insert(param_id, grid);
			self.active_mass.entry(grid)
				.or_insert_with(|| (param_id, SmallVec::new()))
				.1.push((stream_id, req.allowed_tick));
			let Some(tile_index) = self.tile_index(grid) else {
				self.immediate_mass_passes.push((stream_id, grid, req.allowed_tick, None));
				continue;
			};
			if planet_tiles().get(tile_index).is_none() {
				self.immediate_mass_passes.push((stream_id, grid, req.allowed_tick, None));
				continue;
			}
			if let Some(&properties) = self.tile_masses.get(&tile_index) {
				self.immediate_mass_passes.push((stream_id, grid, req.allowed_tick, Some(properties)));
				continue;
			}
			let cancellation = CancellationToken::new();
			self.mass_streams.insert(stream_id, PlanetMassStream {
				grid,
				allowed_tick: req.allowed_tick,
				cancellation: cancellation.clone(),
			});
			self.mass_by_grid.entry(grid).or_default().insert(stream_id);

			let sender = self.sender.clone();
			AsyncPriorityTaskPool::get().spawn(1.0, async move {
				let _span = bevy::log::info_span!("PlanetSource mass").entered();
				if let Some(properties) = planet_mass_properties(tile_index, &cancellation)
					&& !cancellation.is_cancelled()
				{
					let _ = sender.send(PlanetMessage::Mass(stream_id, tile_index, properties));
				}
			});
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			let Some(&grid) = self.mass_by_param.get(&param_id) else { continue };
			self.immediate_mass_passes.retain(|&(_, pending_grid, allowed_tick, _)| {
				pending_grid != grid || !in_cancel_range(allowed_tick, latest, oldest)
			});
			let cancelled: Vec<_> = self.mass_by_grid.get(&grid).into_iter().flatten()
				.filter(|stream| self.mass_streams.get(stream).is_some_and(|stream| in_cancel_range(stream.allowed_tick, latest, oldest)))
				.copied()
				.collect();
			for stream in cancelled {
				self.remove_mass_stream(stream);
			}
			if let Some((_, active_streams)) = self.active_mass.get_mut(&grid) {
				active_streams.retain(|&mut (_, allowed_tick)| !in_cancel_range(allowed_tick, latest, oldest));
				if active_streams.is_empty() {
					self.active_mass.remove(&grid);
					self.mass_by_param.remove(&param_id);
				}
			}
		}
	}
}

fn dirty_planet_source(
	mut node: Single<&mut ProceduralPlanetSource>,
	mut mass: gather::DataDirtier<GridMassParts>,
) {
	let node = &mut *node;
	let mass_tick = mass.current_tick();
	let pending = std::mem::take(&mut node.pending_mass_removals);
	if pending.is_empty() { return; }
	let mass_dirties: SmallVec<[(ParamId, MassDelta); 8]> = pending.into_iter()
		.filter_map(|(grid, removed)| {
			if !node.serves(grid) { return None; }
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

fn finish_planet_chunk_transfer(node: &mut ProceduralPlanetSource, grid: GridId, chunk: IVec3) {
	if !node.pending_mass_transfers.remove(&(grid, chunk)) { return; }
	let Some(tile) = node.tile_index(grid).and_then(|tile_index| planet_tiles().get(tile_index)) else { return };
	let Some(removed) = planet_region_mass_properties(tile, chunk_region(chunk), &CancellationToken::new()) else { return };
	if removed.mass.0 == 0 { return; }
	let given_away = node.given_away_mass.entry(grid).or_insert(MassProperties::ZERO);
	*given_away = given_away.add(removed);
	node.pending_mass_removals.push((grid, removed));
}

fn queue_planet_mass(
	stream_id: streaming_api::StreamId,
	grid: GridId,
	properties: Option<MassProperties>,
	given_away_mass: &HashMap<GridId, MassProperties>,
	mass_pushes: &mut SmallVec<[(streaming_api::StreamId, MassPart); 8]>,
	mass_finishes: &mut SmallVec<[streaming_api::StreamId; 8]>,
) {
	if let Some(mut properties) = properties {
		if let Some(&given_away) = given_away_mass.get(&grid) {
			properties = properties.replaced([(given_away, MassProperties::ZERO)]);
		}
		mass_pushes.push((stream_id, MassPart { properties, error: MassError::ZERO }));
	}
	mass_finishes.push(stream_id);
}

fn pass_planet_data(
	node: Single<(Entity, &mut ProceduralPlanetSource)>,
	scene_nodes: Res<SceneNodeIndex>,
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
			if let Some(grid) = scene_nodes.entity(node_id)
				&& let Some(tile_index) = node.tile_index(grid)
				&& let Some(tile) = planet_tiles().get(tile_index)
			{
				pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: DirtyState::UpToDate,
					data: tile.bounds,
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

	let mut mass_pushes: SmallVec<[(streaming_api::StreamId, MassPart); 8]> = SmallVec::new();
	let mut mass_finishes: SmallVec<[streaming_api::StreamId; 8]> = SmallVec::new();
	for (stream_id, grid, _, properties) in std::mem::take(&mut node.immediate_mass_passes) {
		queue_planet_mass(stream_id, grid, properties, &node.given_away_mass, &mut mass_pushes, &mut mass_finishes);
	}
	let messages: Vec<_> = node.receiver.try_iter().collect();
	for message in &messages {
		if let &PlanetMessage::Mass(stream_id, tile_index, properties) = message {
			node.tile_masses.insert(tile_index, properties);
			if let Some(stream) = node.remove_mass_stream(stream_id) {
				queue_planet_mass(stream_id, stream.grid, Some(properties), &node.given_away_mass, &mut mass_pushes, &mut mass_finishes);
			}
		}
	}
	if !mass_pushes.is_empty() {
		let mut pushes: SmallVec<[Option<GatherPushArgs<GridMassParts>>; 8]> = mass_pushes.iter()
			.map(|&(stream_id, part)| Some(GatherPushArgs {
				source_entity: entity,
				stream_id,
				dirty_state: DirtyState::UpToDate,
				data: part,
			}))
			.collect();
		mass.push(&mut pushes);
	}
	if !mass_finishes.is_empty() {
		let finishes: SmallVec<[GatherFinishArgs; 8]> = mass_finishes.iter()
			.map(|&stream_id| GatherFinishArgs { source_entity: entity, stream_id })
			.collect();
		mass.finish(&finishes);
	}

	let mut voxel_pushes: SmallVec<[Option<GatherPushArgs<VoxelData>>; 8]> = SmallVec::new();
	let mut voxel_finishes: SmallVec<[GatherFinishArgs; 8]> = std::mem::take(&mut node.immediate_finishes)
		.into_iter()
		.map(|stream_id| GatherFinishArgs { source_entity: entity, stream_id })
		.collect();
	let mut chunk_passes: SmallVec<[Option<simple_api::StoragePassDataArgs<ChunkData>>; 8]> = SmallVec::new();
	for (params, data) in std::mem::take(&mut node.immediate_chunk_passes) {
		finish_planet_chunk_transfer(node, params.0, params.1);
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
	for message in messages {
		match message {
			PlanetMessage::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxel_pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: stream.dirty_state,
					data: Arc::new(result),
				}));
			}
			PlanetMessage::Finished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxel_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
			}
			PlanetMessage::Chunk(params, id, data) => {
				if node.chunk_requests.get(&params).is_some_and(|state| state.id == id) {
					node.chunk_requests.remove(&params);
					finish_planet_chunk_transfer(node, params.0, params.1);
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
			PlanetMessage::Mass(..) => {}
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

fn spawn_planet(mut commands: Commands, grids: Res<PlanetGridMap>) {
	let parent = commands
		.spawn((
			RigidBody,
			IsStatic,
			Transform::from_xyz(0.0, 0.0, -2000.0)
		))
		.id();

	let mut grid_map = HashMap::with_capacity(planet_tiles().len());

	for tile in planet_tiles() {
		let rotation = Quat::from_mat3(&Mat3::from_cols(tile.axis_x, tile.axis_y, tile.normal));
		let transform = Transform {
			translation: tile.origin,
			rotation,
			scale: Vec3::ONE,
		};

		let grid_entity = commands
			.spawn((
				transform,
				SceneNodeId::new(),
				Grid::new::<BasicVoxel>(),
				VoxelCollider,
				VoxelMass,
				GridEditIdManager::default(),
				ReplicateVoxels,
			))
			.id();
		grid_map.insert(grid_entity, tile.index);
		commands.entity(parent).add_child(grid_entity);
	}

	let _ = grids.grids.set(grid_map);
}
