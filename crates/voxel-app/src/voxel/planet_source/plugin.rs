use std::collections::HashMap;
use std::sync::{Arc, OnceLock};

use bevy::prelude::*;
use basic_voxel::{BasicVoxel, LodVoxel};
use bile_data::{
	BileDataSchedule, BileDataSystemSet, DirtyState, Request,
	cancel_range::in_cancel_range,
	streaming::{api::StreamId, gather::{self, BileRegisterGather}},
};
use bile_math::NonZeroRegion;
use bile_tiles::TileIndex;
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use tile_data::{VoxelRegionResult, chunk_region};
use voxel_data::voxels::VoxelType;
use voxel_data::grid::{Grid, GridId};
use voxel_physics::{components::VoxelCollider, IsStatic, RigidBody};
use voxel_lightyear::ReplicateVoxels;
use voxel_mass::{ChunkMassTransferred, GridMassParts, MassDelta, MassError, MassPart, MassProperties, VoxelMass, VoxelMassPlugin};
use voxel_sources::{SourceId, VoxelData, VoxelOwnership, VoxelPresence, VoxelRequest, VoxelSourceChanged, VoxelSourcesPlugin, edit::GridEditIdManager};
use voxel_streaming::bounds_of_chunks;
use voxel_tasks::{AsyncPriorityTaskPool, CancellationToken};

use super::generation::{build_planet_region, planet_mass_properties, planet_voxel, planet_lod_voxel};
use super::tiles::{planet_tiles, tile_has_chunk};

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
		let ownership = app.world().resource::<VoxelOwnership>().clone();
		let id = ownership.register_source();
		app.world_mut().spawn((
			Name::new("ProceduralPlanetSource"),
			ProceduralPlanetSource::new(id, ownership, grids.clone()),
		));
		app.register_producer_gather::<VoxelData, ProceduralPlanetSource>()
			.register_producer_gather::<VoxelPresence, ProceduralPlanetSource>()
			.register_producer_gather::<GridMassParts, ProceduralPlanetSource>()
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
	Voxels(StreamId, VoxelRegionResult),
	Finished(StreamId),
}

struct PlanetFinishGuard {
	stream_id: StreamId,
	sender: Sender<PlanetMessage>,
}

impl Drop for PlanetFinishGuard {
	fn drop(&mut self) {
		let _ = self.sender.send(PlanetMessage::Finished(self.stream_id));
	}
}

struct PlanetStream {
	request: VoxelRequest,
	allowed_tick: DirtyState,
	cancellation: CancellationToken,
	dirty_state: DirtyState,
	finished: bool,
}

#[derive(Component)]
struct ProceduralPlanetSource {
	id: SourceId,
	ownership: VoxelOwnership,
	grids: Arc<OnceLock<HashMap<GridId, usize>>>,
	sender: Sender<PlanetMessage>,
	receiver: Receiver<PlanetMessage>,
	streams: FxHashMap<StreamId, PlanetStream>,
	by_params: FxHashMap<VoxelRequest, FxHashSet<StreamId>>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	pending_presence: Vec<(StreamId, GridId, DirtyState)>,
	pending_mass: Vec<(StreamId, GridId, DirtyState)>,
	given_away_mass: HashMap<GridId, MassProperties>,
}

impl ProceduralPlanetSource {
	fn new(id: SourceId, ownership: VoxelOwnership, grids: Arc<OnceLock<HashMap<GridId, usize>>>) -> Self {
		let (sender, receiver) = crossbeam_channel::unbounded();
		Self {
			id,
			ownership,
			grids,
			sender,
			receiver,
			streams: FxHashMap::default(),
			by_params: FxHashMap::default(),
			requests: FxHashMap::default(),
			pending_presence: Vec::new(),
			pending_mass: Vec::new(),
			given_away_mass: HashMap::new(),
		}
	}

	fn tile_index(&self, grid_id: GridId) -> Option<usize> {
		self.grids.get()?.get(&grid_id).copied()
	}

	fn serves(&self, grid: GridId) -> bool {
		self.tile_index(grid).is_some_and(|tile_index| planet_tiles().get(tile_index).is_some())
	}

	fn dirty_region(&mut self, grid: GridId, region: NonZeroRegion, tick: u64, voxels: &mut gather::DataDirtier<VoxelData>) {
		let mut overlapping = Vec::new();
		if let Some(index) = self.requests.get(&grid) {
			index.for_each_overlapping(region, |request| overlapping.push(request));
		}
		for request in overlapping {
			let mut dirtied_finished = false;
			for stream_id in self.by_params.get(&request).into_iter().flatten() {
				if let Some(stream) = self.streams.get_mut(stream_id) {
					if stream.finished {
						dirtied_finished = true;
					} else {
						stream.dirty_state = stream.dirty_state.min(DirtyState::Dirty { tick });
					}
				}
			}
			if dirtied_finished {
				voxels.mark_dirty(&request, tick, None);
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

impl gather::ProducingNodeAPI<VoxelData> for ProceduralPlanetSource {
	fn cost(&self, request: &Request<VoxelData>) -> Option<f32> {
		self.serves(request.params.grid).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<VoxelData>) {
		let params = request.params;
		let cancellation = CancellationToken::new();
		self.streams.insert(stream_id, PlanetStream {
			request: params,
			allowed_tick: request.allowed_tick,
			cancellation: cancellation.clone(),
			dirty_state: DirtyState::UpToDate,
			finished: false,
		});
		self.by_params.entry(params).or_default().insert(stream_id);
		self.requests.entry(params.grid).or_default().insert(params);

		let guard = PlanetFinishGuard { stream_id, sender: self.sender.clone() };
		let Some(tile_index) = self.tile_index(params.grid) else { return };
		let Some(tile) = planet_tiles().get(tile_index) else { return };
		let mut owned_chunks = self.ownership.owned_chunks(self.id, true, params.grid, params.area);
		owned_chunks.retain(|&chunk| tile_has_chunk(tile, chunk));
		if owned_chunks.is_empty() { return; }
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
				build_planet_region(tile_index, region, &owned_chunks, lod, &cancellation, planet_voxel)
			} else {
				build_planet_region(tile_index, region, &owned_chunks, lod, &cancellation, planet_lod_voxel)
			};
			if !cancellation.is_cancelled() && let Some(voxels) = voxels {
				let _ = _guard.sender.send(PlanetMessage::Voxels(stream_id, VoxelRegionResult { area: region, lod, voxels }));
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

impl gather::ProducingNodeAPI<VoxelPresence> for ProceduralPlanetSource {
	fn cost(&self, request: &Request<VoxelPresence>) -> Option<f32> {
		self.serves(request.params).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<VoxelPresence>) {
		self.pending_presence.push((stream_id, request.params, request.allowed_tick));
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		self.pending_presence.retain(|&(_, pending_grid, allowed_tick)| pending_grid != *grid || !in_cancel_range(allowed_tick, latest, oldest));
	}
}

impl gather::ProducingNodeAPI<GridMassParts> for ProceduralPlanetSource {
	fn cost(&self, request: &Request<GridMassParts>) -> Option<f32> {
		self.serves(request.params).then_some(1.0)
	}

	fn request(&mut self, stream_id: StreamId, request: Request<GridMassParts>) {
		self.pending_mass.push((stream_id, request.params, request.allowed_tick));
	}

	fn cancel(&mut self, grid: &GridId, latest: DirtyState, oldest: Option<u64>) {
		self.pending_mass.retain(|&(_, pending_grid, allowed_tick)| pending_grid != *grid || !in_cancel_range(allowed_tick, latest, oldest));
	}
}

fn dirty_planet_source(
	node: Single<&mut ProceduralPlanetSource>,
	mut changes: MessageReader<VoxelSourceChanged>,
	mut voxels: gather::DataDirtier<VoxelData>,
	mut transferred: MessageReader<ChunkMassTransferred>,
	mut mass: gather::DataDirtier<GridMassParts>,
) {
	let mut node = node.into_inner();
	let node = &mut *node;
	let tick = voxels.current_tick();
	for change in changes.read() {
		if change.source.is_none_or(|source| source == node.id) {
			node.dirty_region(change.grid, change.region, tick, &mut voxels);
		}
	}
	let mass_tick = mass.current_tick();
	for transferred in transferred.read() {
		if !node.serves(transferred.grid) { continue; }
		let given_away = node.given_away_mass.entry(transferred.grid).or_insert(MassProperties::ZERO);
		*given_away = given_away.add(transferred.mass);
		mass.mark_dirty(&transferred.grid, mass_tick, Some(&MassDelta { removed: transferred.mass, ..default() }));
	}
}

fn pass_planet_data(
	node: Single<(Entity, &mut ProceduralPlanetSource)>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut presence: gather::DataPasser<VoxelPresence>,
	mut mass: gather::DataPasser<GridMassParts>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	for (stream_id, grid, _) in std::mem::take(&mut node.pending_presence) {
		if let Some(tile_index) = node.tile_index(grid)
			&& let Some(tile) = planet_tiles().get(tile_index)
		{
			for &chunk in &tile.present_chunks {
				presence.push(entity, stream_id, &grid, DirtyState::UpToDate, chunk_region(chunk));
			}
		}
		presence.finish(entity, stream_id, &grid);
	}
	for (stream_id, grid, _) in std::mem::take(&mut node.pending_mass) {
		if let Some(tile) = node.tile_index(grid).and_then(|tile_index| planet_tiles().get(tile_index)) {
			let mut properties = planet_mass_properties(tile);
			if let Some(&given_away) = node.given_away_mass.get(&grid) {
				properties = properties.replaced([(given_away, MassProperties::ZERO)]);
			}
			mass.push(entity, stream_id, &grid, DirtyState::UpToDate, MassPart { properties, error: MassError::ZERO });
		}
		mass.finish(entity, stream_id, &grid);
	}
	for message in node.receiver.try_iter() {
		match message {
			PlanetMessage::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxels.push(entity, stream_id, &stream.request, stream.dirty_state, Arc::new(result));
			}
			PlanetMessage::Finished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxels.finish(entity, stream_id, &stream.request);
			}
		}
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
				Grid::new::<BasicVoxel>(),
				VoxelCollider,
				VoxelMass,
				GridEditIdManager::default(),
				ReplicateVoxels,
			))
			.id();
		if let Some(bounds) = bounds_of_chunks(tile.present_chunks.iter().copied()) {
			commands.entity(grid_entity).insert(bounds);
		}
		grid_map.insert(grid_entity, tile.index);
		commands.entity(parent).add_child(grid_entity);
	}

	let _ = grids.grids.set(grid_map);
}
