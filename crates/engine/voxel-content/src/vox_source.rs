use std::marker::PhantomData;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock, RwLock};

use bevy::prelude::*;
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
use bile_scene::{NodeBoundsParts, SceneNodeId, SceneNodeIndex};
use bile_tiles::{TileIndex, TileKeySet};
use crossbeam_channel::{Receiver, Sender};
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;
use voxel_data::{
	compressed_voxels::CompressedVoxels,
	grid::GridId,
	voxels::{VoxelType, Voxels},
};
use voxel_mass::{GridMassParts, MassDelta, MassError, MassPart, MassProperties, VoxelMassPlugin, VoxelMassReaders, mass_properties_of_voxels};
use voxel_sources::{ChunkData, ChunkKey, VoxelData, VoxelRequest, VoxelSourcesPlugin, chunk_ownership_tick};
use voxel_tasks::{AsyncPriorityTaskPool, CancellationToken};
use voxel_trees::grid_tree::NonZeroRegion;
use tile_data::{CHUNK_SIZE, VoxelRegionResult, chunk_aligned, chunk_of, chunk_origin, chunk_region};


#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoxMaterial {
	pub palette_index: u8,
	pub color: [u8; 4],
}

pub trait VoxMaterialVoxel: VoxelType {
	fn from_vox_material(material: VoxMaterial) -> Self;
}

enum VoxMessage {
	Voxels(streaming_api::StreamId, VoxelRegionResult),
	Finished(streaming_api::StreamId),
	Chunk((GridId, IVec3), u64, Option<Arc<Voxels>>),
	Bounds(streaming_api::StreamId, SceneNodeId, Option<NonZeroRegion>),
}

struct VoxChunkRequest {
	id: u64,
	allowed_ticks: Vec<DirtyState>,
	cancellation: CancellationToken,
}

struct VoxFinishGuard {
	stream_id: streaming_api::StreamId,
	sender: Sender<VoxMessage>,
}

impl Drop for VoxFinishGuard {
	fn drop(&mut self) {
		let _ = self.sender.send(VoxMessage::Finished(self.stream_id));
	}
}

struct VoxStream {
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

/// Serves the voxels of `.vox` files to the grids with a [`VoxFileGrid`] of the same voxel type.
#[derive(Component)]
pub struct VoxFileSource<T: VoxMaterialVoxel> {
	given_chunks: FxHashMap<GridId, TileKeySet<ChunkKey>>,
	next_chunk_request_id: u64,
	chunk_requests: FxHashMap<(GridId, IVec3), VoxChunkRequest>,
	active_chunks: FxHashMap<(GridId, IVec3), ChunkActiveState>,
	chunk_by_param: FxHashMap<ParamId, (GridId, IVec3)>,
	immediate_chunk_passes: Vec<((GridId, IVec3), Option<Arc<Voxels>>)>,
	inner: Arc<VoxFileSourceInner<T>>,
	masses: FxHashMap<GridId, (GridBinding, MassProperties)>,
	given_away_mass: FxHashMap<GridId, MassProperties>,
	pending_mass_transfers: FxHashSet<(GridId, IVec3)>,
	pending_mass_removals: Vec<(GridId, MassProperties)>,
	sender: Sender<VoxMessage>,
	receiver: Receiver<VoxMessage>,
	streams: FxHashMap<streaming_api::StreamId, VoxStream>,
	voxel_param_ids: FxHashMap<VoxelRequest, ParamId>,
	voxel_by_param: FxHashMap<ParamId, (VoxelRequest, SmallVec<[streaming_api::StreamId; 1]>)>,
	requests: FxHashMap<GridId, TileIndex<VoxelRequest>>,
	immediate_finishes: Vec<streaming_api::StreamId>,
	pending_bounds: Vec<(streaming_api::StreamId, SceneNodeId, ParamId, DirtyState)>,
	bounds_streams: FxHashMap<streaming_api::StreamId, (SceneNodeId, ParamId, DirtyState, CancellationToken)>,
	active_mass: FxHashMap<GridId, (ParamId, SmallVec<[(streaming_api::StreamId, DirtyState); 1]>)>,
	mass_by_param: FxHashMap<ParamId, GridId>,
	pending_mass: Vec<(streaming_api::StreamId, GridId)>,
}

pub struct VoxFileSourcePlugin<T: VoxMaterialVoxel>(PhantomData<fn() -> T>);

impl<T: VoxMaterialVoxel> Default for VoxFileSourcePlugin<T> {
	fn default() -> Self { Self(PhantomData) }
}

impl<T: VoxMaterialVoxel> Plugin for VoxFileSourcePlugin<T> {
	fn build(&self, app: &mut App) {
		if !app.is_plugin_added::<VoxelSourcesPlugin>() {
			app.add_plugins(VoxelSourcesPlugin);
		}
		if !app.is_plugin_added::<VoxelMassPlugin>() {
			app.add_plugins(VoxelMassPlugin::default());
		}
		app.world_mut().spawn((
			Name::new(std::any::type_name::<VoxFileSource<T>>()),
			VoxFileSource::<T>::new(),
		));
		app.register_producer_gather::<VoxelData, VoxFileSource<T>>()
			.register_producer_gather::<NodeBoundsParts, VoxFileSource<T>>()
			.register_producer_gather::<GridMassParts, VoxFileSource<T>>()
			.register_ownership_fulfiller::<ChunkData, VoxFileSource<T>>()
			.add_systems(PreUpdate, sync_vox_bindings::<T>)
			.add_systems(BileDataSchedule, (
				dirty_vox_source::<T>.in_set(BileDataSystemSet::PropagateDirty),
				pass_vox_data::<T>.in_set(BileDataSystemSet::PassData),
			));
	}
}

struct VoxFileSourceInner<T: VoxMaterialVoxel> {
	_voxel_type: PhantomData<T>,
	bindings: RwLock<FxHashMap<GridId, ResolvedGridBinding>>,
	files: Mutex<FxHashMap<PathBuf, Arc<OnceLock<FileCache>>>>,
}

#[derive(Clone, PartialEq, Eq)]
struct GridBinding {
	path: PathBuf,
	offset: IVec3,
}

#[derive(Clone)]
struct ResolvedGridBinding {
	binding: GridBinding,
	file: Arc<OnceLock<FileCache>>,
}

/// The `.vox` file a grid's voxels come from, placed at an offset in the grid.
#[derive(Component)]
pub struct VoxFileGrid<T: VoxMaterialVoxel> {
	binding: GridBinding,
	_voxel_type: PhantomData<fn() -> T>,
}

impl<T: VoxMaterialVoxel> VoxFileGrid<T> {
	pub fn new(path: impl Into<PathBuf>, pos: Vec3) -> Self {
		Self { binding: GridBinding { path: path.into(), offset: pos.as_ivec3() }, _voxel_type: PhantomData }
	}
}

impl<T: VoxMaterialVoxel> Clone for VoxFileGrid<T> {
	fn clone(&self) -> Self { Self { binding: self.binding.clone(), _voxel_type: PhantomData } }
}

#[derive(Default)]
struct FileCache {
	chunks: FxHashMap<IVec3, CompressedVoxels>,
	available_area: Option<NonZeroRegion>,
	load_failed: bool,
}

impl<T: VoxMaterialVoxel> VoxFileSource<T> {
	pub fn new() -> Self {
		let (sender, receiver) = crossbeam_channel::unbounded();
		Self {
			given_chunks: FxHashMap::default(),
			next_chunk_request_id: 0,
			chunk_requests: FxHashMap::default(),
			active_chunks: FxHashMap::default(),
			chunk_by_param: FxHashMap::default(),
			immediate_chunk_passes: Vec::new(),
			inner: Arc::new(VoxFileSourceInner {
				_voxel_type: PhantomData,
				bindings: RwLock::new(FxHashMap::default()),
				files: Mutex::new(FxHashMap::default()),
			}),
			masses: FxHashMap::default(),
			given_away_mass: FxHashMap::default(),
			pending_mass_transfers: FxHashSet::default(),
			pending_mass_removals: Vec::new(),
			sender,
			receiver,
			streams: FxHashMap::default(),
			voxel_param_ids: FxHashMap::default(),
			voxel_by_param: FxHashMap::default(),
			requests: FxHashMap::default(),
			immediate_finishes: Vec::new(),
			pending_bounds: Vec::new(),
			bounds_streams: FxHashMap::default(),
			active_mass: FxHashMap::default(),
			mass_by_param: FxHashMap::default(),
			pending_mass: Vec::new(),
		}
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

impl<T: VoxMaterialVoxel> VoxFileSourceInner<T> {
	fn binding(&self, grid: GridId) -> Option<ResolvedGridBinding> {
		self.bindings.read().unwrap().get(&grid).cloned()
	}

	fn file_slot(&self, path: &Path) -> Arc<OnceLock<FileCache>> {
		let mut files = self.files.lock().unwrap();
		if let Some(slot) = files.get(path) {
			return slot.clone();
		}
		let slot = Arc::new(OnceLock::new());
		files.insert(path.to_path_buf(), slot.clone());
		slot
	}

	fn get_or_load_file<'a>(slot: &'a OnceLock<FileCache>, path: &Path) -> &'a FileCache {
		slot.get_or_init(|| Self::load_file(path))
	}

	fn load_file(path: &Path) -> FileCache {
		let mut cache = FileCache::default();

		let Ok(bytes) = std::fs::read(path) else {
			cache.load_failed = true;
			return cache;
		};
		let Ok(dot_vox_data) = dot_vox::load_bytes(&bytes) else {
			cache.load_failed = true;
			return cache;
		};

		#[derive(Clone, Copy)]
		struct Frame {
			translation: Vec3,
			rotation: Quat,
			flip: IVec3,
		}

		let mut chunk_points: FxHashMap<IVec3, Vec<(UVec3, T)>> = FxHashMap::default();
		let mut current_chunk: Option<IVec3> = None;
		let mut current_points = Vec::new();
		let mut touched_bounds: Option<(IVec3, IVec3)> = None;
		let mut stack: Vec<(u32, Frame)> = vec![(0, Frame {
			translation: Vec3::ZERO,
			rotation: Quat::IDENTITY,
			flip: IVec3::new(1, 1, -1),
		})];
		while let Some((scene_id, pose)) = stack.pop() {
			let flush_current_chunk = |
				chunk_points: &mut FxHashMap<IVec3, Vec<(UVec3, T)>>,
				current_chunk: &mut Option<IVec3>,
				current_points: &mut Vec<(UVec3, T)>
			| {
				if let Some(chunk) = current_chunk.take() {
					chunk_points.insert(chunk, std::mem::take(current_points));
				}
			};
			let Some(node) = dot_vox_data.scenes.get(scene_id as usize) else { continue };
			match node {
				dot_vox::SceneNode::Transform { frames, child, .. } => {
					let Some(frame) = frames.first() else { continue };
					let pos = frame.position().unwrap_or(dot_vox::Position { x: 0, y: 0, z: 0 });
					let (rot, flip_vec) = frame.orientation().map(|q| {
						let (qarr, varr) = q.to_quat_scale();
						let q = Quat::from_array(qarr);
						let q = Quat::from_xyzw(q.x, q.z, -q.y, q.w);
						(q, Vec3::from_array(varr).as_ivec3())
					}).unwrap_or((Quat::IDENTITY, IVec3::ONE));
					stack.push((*child, Frame {
						translation: pose.translation + pose.rotation * Vec3::new(pos.x as f32, pos.z as f32, -pos.y as f32),
						rotation: pose.rotation * rot,
						flip: pose.flip * IVec3::new(flip_vec.x, flip_vec.z, flip_vec.y),
					}));
				}
				dot_vox::SceneNode::Group { children, .. } => {
					for child in children {
						stack.push((*child, pose));
					}
				}
				dot_vox::SceneNode::Shape { models, .. } => {
					for shape_model in models {
						let Some(model) = dot_vox_data.models.get(shape_model.model_id as usize) else { continue };
						let half = Vec3::new(
							model.size.x as f32 / 2.0,
							model.size.z as f32 / 2.0,
							model.size.y as f32 / 2.0,
						).floor();
						let base = pose.translation - pose.rotation * (half * pose.flip.as_vec3());
						let flip_min = pose.flip.min(IVec3::ZERO);
						for voxel in &model.voxels {
							let local = IVec3::new(voxel.x as i32, voxel.z as i32, voxel.y as i32) * pose.flip + flip_min;
							let source_pos = (base + pose.rotation * local.as_vec3()).as_ivec3();
							let chunk = chunk_of(source_pos);
							if current_chunk != Some(chunk) {
								flush_current_chunk(&mut chunk_points, &mut current_chunk, &mut current_points);
								current_chunk = Some(chunk);
								current_points = chunk_points.remove(&chunk).unwrap_or_default();
							}
							let local = source_pos.rem_euclid(IVec3::splat(CHUNK_SIZE as i32)).as_uvec3();
							let palette = dot_vox_data.palette[voxel.i as usize];
							let material = VoxMaterial {
								palette_index: voxel.i,
								color: [palette.r, palette.g, palette.b, palette.a],
							};
							current_points.push((local, T::from_vox_material(material)));
							touched_bounds = Some(match touched_bounds {
								Some((min, max)) => (min.min(chunk), max.max(chunk)),
								None => (chunk, chunk),
							});
						}
					}
				}
			}
		}

		if let Some(chunk) = current_chunk.take() {
			chunk_points.insert(chunk, std::mem::take(&mut current_points));
		}

		cache.available_area = touched_bounds.and_then(|(min, max)| NonZeroRegion::from_min_end(chunk_origin(min), chunk_origin(max + IVec3::ONE)));

		for (chunk, points) in chunk_points {
			let voxel_refs: Vec<_> = points.iter().map(|(pos, voxel)| (*pos, voxel.get_ref())).collect();
			let mut voxels = Voxels::new::<T>();
			voxels.add_voxels(&voxel_refs);
			if let Ok(compressed) = CompressedVoxels::new(&voxels, 0) {
				cache.chunks.insert(chunk, compressed);
			}
		}

		cache
	}

	fn source_chunk(file: &FileCache, chunk: IVec3) -> Option<Voxels> {
		file.chunks.get(&chunk)?.decompress().ok()
	}

	fn translated_chunk(file: &FileCache, offset: IVec3, grid_chunk: IVec3) -> Option<Voxels> {
		let grid_chunk_origin = grid_chunk * CHUNK_SIZE as i32;
		let source_min = grid_chunk_origin - offset;
		let source_max_exclusive = source_min + IVec3::splat(CHUNK_SIZE as i32);
		let source_chunk_min = chunk_of(source_min);
		let source_chunk_max = chunk_of(source_max_exclusive - IVec3::ONE);

		let mut out = Voxels::new::<T>();
		for z in source_chunk_min.z..=source_chunk_max.z {
			for y in source_chunk_min.y..=source_chunk_max.y {
				for x in source_chunk_min.x..=source_chunk_max.x {
					let source_chunk = IVec3::new(x, y, z);
					let source_chunk_origin = source_chunk * CHUNK_SIZE as i32;
					let local_min = source_min.max(source_chunk_origin) - source_chunk_origin;
					let local_max = source_max_exclusive.min(source_chunk_origin + IVec3::splat(CHUNK_SIZE as i32)) - source_chunk_origin;
					let local_size = local_max - local_min;
					if local_size.cmple(IVec3::ZERO).any() { continue; }
					let Some(source_voxels) = Self::source_chunk(file, source_chunk) else { continue };
					out.merge_region_from(
						&source_voxels,
						NonZeroRegion::new(local_min, local_size.as_uvec3()),
						source_chunk_origin + offset - grid_chunk_origin,
					);
				}
			}
		}
		if out.is_empty() { None } else { Some(out) }
	}

	fn translated_available_area(resolved: &ResolvedGridBinding) -> Option<NonZeroRegion> {
		let file = Self::get_or_load_file(&resolved.file, &resolved.binding.path);
		let area = file.available_area?;
		Some(chunk_aligned(area.translated(resolved.binding.offset)))
	}
}

impl<T: VoxMaterialVoxel> gather::ProducingNodeAPI<VoxelData> for VoxFileSource<T> {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<VoxelData>]) {
		let mut added_requests: SmallVec<[VoxelRequest; 8]> = SmallVec::new();
		for req in requests {
			let stream_id = req.stream_id;
			let param_id = req.param_id;
			let params = req.params;
			let Some(binding) = self.inner.binding(params.grid) else {
				self.immediate_finishes.push(stream_id);
				continue;
			};
			let cancellation = CancellationToken::new();
			self.streams.insert(stream_id, VoxStream {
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

			let guard = VoxFinishGuard { stream_id, sender: self.sender.clone() };
			if let Some(file) = binding.file.get() {
				let Some(available) = file.available_area.map(|area| chunk_aligned(area.translated(binding.binding.offset))) else { continue };
				if !available.intersects(params.area) { continue; }
			}
			let mut given = FxHashSet::default();
			if let Some(given_set) = self.given_chunks.get(&params.grid) {
				given_set.for_each_overlapping(params.area, |ChunkKey(chunk)| {
					given.insert(chunk);
				});
			}
			AsyncPriorityTaskPool::get().spawn(1.0, async move {
				let _guard = guard;
				let _span = bevy::log::info_span!("VoxSource build").entered();
				let file = VoxFileSourceInner::<T>::get_or_load_file(&binding.file, &binding.binding.path);
				let offset = binding.binding.offset;
				let chunk_span = IVec3::splat(CHUNK_SIZE as i32 - 1);
				let mut target_chunks = FxHashSet::default();
				for &source_chunk in file.chunks.keys() {
					let translated_min = chunk_origin(source_chunk) + offset;
					let translated_max = translated_min + chunk_span;
					let overlap_min = translated_min.max(params.area.min());
					let overlap_max = translated_max.min(params.area.max());
					if !overlap_min.cmple(overlap_max).all() { continue; }
					let g_min = chunk_of(overlap_min);
					let g_max = chunk_of(overlap_max);
					for z in g_min.z..=g_max.z {
						for y in g_min.y..=g_max.y {
							for x in g_min.x..=g_max.x {
								let chunk = IVec3::new(x, y, z);
								if !given.contains(&chunk) {
									target_chunks.insert(chunk);
								}
							}
						}
					}
				}
				for chunk in target_chunks {
					if cancellation.is_cancelled() { break; }
					if let Some(voxels) = VoxFileSourceInner::<T>::translated_chunk(file, offset, chunk) {
						let _ = _guard.sender.send(VoxMessage::Voxels(
							stream_id,
							VoxelRegionResult { area: chunk_region(chunk), lod: 0, voxels },
						));
					}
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

impl<T: VoxMaterialVoxel> simple_api::SimpleFulfillerAPI<ChunkData> for VoxFileSource<T> {
	fn cost(&self, requests: &[simple_api::CostArgs<'_, ChunkData>]) -> SmallVec<[Option<f32>; 4]> {
		let bindings = self.inner.bindings.read().unwrap();
		requests.iter().map(|request| {
			let &(grid, chunk) = request.params;
			(bindings.contains_key(&grid) && self.given_chunks.get(&grid).is_none_or(|chunks| !chunks.contains(ChunkKey(chunk)))).then_some(1.0)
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
			let Some(binding) = self.inner.binding(grid) else {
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
			self.chunk_requests.insert((grid, chunk), VoxChunkRequest {
				id,
				allowed_ticks: vec![allowed_tick],
				cancellation: cancellation.clone(),
			});
			AsyncPriorityTaskPool::get().spawn(1.0, async move {
				let _span = bevy::log::info_span!("VoxSource chunk build").entered();
				if cancellation.is_cancelled() { return; }
				let file = VoxFileSourceInner::<T>::get_or_load_file(&binding.file, &binding.binding.path);
				let voxels = VoxFileSourceInner::<T>::translated_chunk(file, binding.binding.offset, chunk).map(Arc::new);
				if !cancellation.is_cancelled() {
					let _ = sender.send(VoxMessage::Chunk((grid, chunk), id, voxels));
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

impl<T: VoxMaterialVoxel> OwnershipFulfillerAPI<ChunkData> for VoxFileSource<T> {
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
			for &ChunkKey(chunk) in &newly_given {
				self.pending_mass_transfers.insert((grid, chunk));
				regions.push(chunk_region(chunk));
			}
			self.mark_in_flight_dirty_regions(grid, &regions, tick);
		}
	}

	fn gain_ownership(&mut self, _: &mut DynOwnershipFulfillerParams<ChunkData>, _: &mut [Option<GainOwnershipArgs<ChunkData>>]) {}
}

impl<T: VoxMaterialVoxel> gather::ProducingNodeAPI<NodeBoundsParts> for VoxFileSource<T> {
	fn request(&mut self, requests: &[streaming_api::RequestArgs<NodeBoundsParts>]) {
		for req in requests {
			self.pending_bounds.push((req.stream_id, req.params, req.param_id, req.allowed_tick));
		}
	}

	fn cancel(&mut self, cancels: &[streaming_api::CancelArgs]) {
		for &streaming_api::CancelArgs { param_id, latest, oldest } in cancels {
			self.pending_bounds.retain(|&(_, _, pending_param_id, allowed_tick)| pending_param_id != param_id || !in_cancel_range(allowed_tick, latest, oldest));
			let cancelled: Vec<_> = self.bounds_streams.iter()
				.filter(|(_, (_, stream_param_id, allowed_tick, _))| *stream_param_id == param_id && in_cancel_range(*allowed_tick, latest, oldest))
				.map(|(&stream, _)| stream)
				.collect();
			for stream in cancelled {
				if let Some((_, _, _, cancellation)) = self.bounds_streams.remove(&stream) {
					cancellation.cancel();
				}
			}
		}
	}
}

impl<T: VoxMaterialVoxel> gather::ProducingNodeAPI<GridMassParts> for VoxFileSource<T> {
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

fn sync_vox_bindings<T: VoxMaterialVoxel>(
	mut node: Single<&mut VoxFileSource<T>>,
	bound: Query<(Entity, &VoxFileGrid<T>), Changed<VoxFileGrid<T>>>,
	mut unbound: RemovedComponents<VoxFileGrid<T>>,
) {
	for grid in unbound.read() {
		node.inner.bindings.write().unwrap().remove(&grid);
		node.masses.remove(&grid);
		node.given_away_mass.remove(&grid);
		node.given_chunks.remove(&grid);
		node.pending_mass_transfers.retain(|&(pending_grid, _)| pending_grid != grid);
	}
	for (grid, binding) in &bound {
		let file = node.inner.file_slot(&binding.binding.path);
		node.inner.bindings.write().unwrap().insert(grid, ResolvedGridBinding {
			binding: binding.binding.clone(),
			file,
		});
	}
}

fn dirty_vox_source<T: VoxMaterialVoxel>(
	mut node: Single<&mut VoxFileSource<T>>,
	mut mass: gather::DataDirtier<GridMassParts>,
) {
	let node = &mut *node;
	let mass_tick = mass.current_tick();
	let pending = std::mem::take(&mut node.pending_mass_removals);
	if pending.is_empty() { return; }
	let bindings = node.inner.bindings.read().unwrap();
	let mass_dirties: SmallVec<[(ParamId, MassDelta); 8]> = pending.into_iter()
		.filter_map(|(grid, removed)| {
			if !bindings.contains_key(&grid) { return None; }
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

fn finish_vox_chunk_transfer<T: VoxMaterialVoxel>(
	node: &mut VoxFileSource<T>,
	readers: &VoxelMassReaders,
	grid: GridId,
	chunk: IVec3,
	data: &Option<Arc<Voxels>>,
) {
	if !node.pending_mass_transfers.remove(&(grid, chunk)) { return; }
	let Some(voxels) = data else { return };
	let removed = mass_properties_of_voxels(readers, voxels, chunk_origin(chunk)).unwrap_or(MassProperties::ZERO);
	let given_away = node.given_away_mass.entry(grid).or_insert(MassProperties::ZERO);
	*given_away = given_away.add(removed);
	node.pending_mass_removals.push((grid, removed));
}

fn pass_vox_data<T: VoxMaterialVoxel>(
	node: Single<(Entity, &mut VoxFileSource<T>)>,
	scene_nodes: Res<SceneNodeIndex>,
	readers: Res<VoxelMassReaders>,
	mut voxels: gather::DataPasser<VoxelData>,
	mut chunks: simple_api::DataPasser<ChunkData>,
	mut bounds: gather::DataPasser<NodeBoundsParts>,
	mut mass: gather::DataPasser<GridMassParts>,
) {
	let (entity, mut node) = node.into_inner();
	let node = &mut *node;
	let mut bound_pushes: SmallVec<[(streaming_api::StreamId, NonZeroRegion); 8]> = SmallVec::new();
	let mut bound_finishes: SmallVec<[streaming_api::StreamId; 8]> = SmallVec::new();
	for (stream_id, node_id, param_id, allowed_tick) in std::mem::take(&mut node.pending_bounds) {
		let Some(binding) = scene_nodes.entity(node_id).and_then(|grid| node.inner.binding(grid)) else {
			bound_finishes.push(stream_id);
			continue;
		};
		if let Some(file) = binding.file.get() {
			if let Some(region) = file.available_area.map(|area| chunk_aligned(area.translated(binding.binding.offset))) {
				bound_pushes.push((stream_id, region));
			}
			bound_finishes.push(stream_id);
		} else {
			let cancellation = CancellationToken::new();
			let sender = node.sender.clone();
			node.bounds_streams.insert(stream_id, (node_id, param_id, allowed_tick, cancellation.clone()));
			AsyncPriorityTaskPool::get().spawn(1.0, async move {
				let _span = bevy::log::info_span!("VoxSource bounds").entered();
				if cancellation.is_cancelled() { return; }
				let region = VoxFileSourceInner::<T>::translated_available_area(&binding);
				if !cancellation.is_cancelled() {
					let _ = sender.send(VoxMessage::Bounds(stream_id, node_id, region));
				}
			});
		}
	}

	let pending_mass = std::mem::take(&mut node.pending_mass);
	if !pending_mass.is_empty() {
		let mut pushes: SmallVec<[Option<GatherPushArgs<GridMassParts>>; 8]> = SmallVec::new();
		for &(stream_id, grid) in &pending_mass {
			if let Some(mut part) = node.grid_mass(grid, &readers) {
				if let Some(&given_away) = node.given_away_mass.get(&grid) {
					part.properties = part.properties.replaced([(given_away, MassProperties::ZERO)]);
				}
				pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: DirtyState::UpToDate,
					data: part,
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
	for (params, data) in std::mem::take(&mut node.immediate_chunk_passes) {
		finish_vox_chunk_transfer(node, &readers, params.0, params.1, &data);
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
	let messages: Vec<_> = node.receiver.try_iter().collect();
	for message in messages {
		match message {
			VoxMessage::Voxels(stream_id, result) => {
				let Some(stream) = node.streams.get(&stream_id).filter(|stream| !stream.finished) else { continue };
				voxel_pushes.push(Some(GatherPushArgs {
					source_entity: entity,
					stream_id,
					dirty_state: stream.dirty_state,
					data: Arc::new(result),
				}));
			}
			VoxMessage::Finished(stream_id) => {
				let Some(stream) = node.streams.get_mut(&stream_id).filter(|stream| !stream.finished) else { continue };
				stream.finished = true;
				voxel_finishes.push(GatherFinishArgs { source_entity: entity, stream_id });
			}
			VoxMessage::Chunk(params, id, data) => {
				if node.chunk_requests.get(&params).is_some_and(|state| state.id == id) {
					node.chunk_requests.remove(&params);
					finish_vox_chunk_transfer(node, &readers, params.0, params.1, &data);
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
			VoxMessage::Bounds(stream_id, _node_id, region) => {
				if node.bounds_streams.remove(&stream_id).is_some() {
					if let Some(region) = region {
						bound_pushes.push((stream_id, region));
					}
					bound_finishes.push(stream_id);
				}
			}
		}
	}
	if !bound_pushes.is_empty() {
		let mut pushes: SmallVec<[Option<GatherPushArgs<NodeBoundsParts>>; 8]> = bound_pushes.iter()
			.map(|&(stream_id, region)| Some(GatherPushArgs {
				source_entity: entity,
				stream_id,
				dirty_state: DirtyState::UpToDate,
				data: region,
			}))
			.collect();
		bounds.push(&mut pushes);
	}
	if !bound_finishes.is_empty() {
		let finishes: SmallVec<[GatherFinishArgs; 8]> = bound_finishes.iter()
			.map(|&stream_id| GatherFinishArgs { source_entity: entity, stream_id })
			.collect();
		bounds.finish(&finishes);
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

impl<T: VoxMaterialVoxel> Default for VoxFileSource<T> {
	fn default() -> Self {
		Self::new()
	}
}

pub fn vox_file_source<T: VoxMaterialVoxel>() -> VoxFileSource<T> {
	VoxFileSource::new()
}

impl<T: VoxMaterialVoxel> VoxFileSource<T> {
	fn grid_mass(&mut self, grid: GridId, readers: &VoxelMassReaders) -> Option<MassPart> {
		let resolved = self.inner.binding(grid)?;
		if let Some((current, mass)) = self.masses.get(&grid) && current == &resolved.binding {
			return Some(MassPart { properties: *mass, error: MassError::ZERO });
		}
		let file = VoxFileSourceInner::<T>::get_or_load_file(&resolved.file, &resolved.binding.path);
		let mut mass = MassProperties::ZERO;
		for (&chunk, compressed) in &file.chunks {
			let voxels = compressed.decompress().expect("cached VOX chunk failed to decompress");
			let origin = chunk_origin(chunk) + resolved.binding.offset;
			let Some(exact) = mass_properties_of_voxels(readers, &voxels, origin) else { continue };
			mass = mass.add(exact);
		}
		self.masses.insert(grid, (resolved.binding, mass));
		Some(MassPart { properties: mass, error: MassError::ZERO })
	}
}
