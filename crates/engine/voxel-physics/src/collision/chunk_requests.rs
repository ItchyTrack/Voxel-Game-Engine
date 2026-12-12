use bevy::prelude::*;

use bevy::ecs::component::ComponentIdFor;
use bile_math::{NonZeroRegion, aabb_corners, aabb_of_transformed_aabb};
use bile_scene::{NodeBounds, SceneQuery};
use bile_tiles::{TileClassReady, TileInstances, TileKey};
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;
use tile_data::{CHUNK_SIZE, chunk_origin, chunk_region, chunks_in};
use voxel_query::OccupancyTileClass;

use crate::components::{IsStatic, RigidBody, VoxelCollider};

#[derive(Component, Default)]
pub struct PhysicsConsumer {
	pending: FxHashSet<(Entity, TileKey)>,
}

#[derive(Component, Default)]
pub struct WantedChunks(FxHashSet<IVec3>);

fn overlap(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> bool {
	a.0.cmple(b.1).all() && b.0.cmple(a.1).all()
}

pub fn ensure_wanted_chunks(
	mut commands: Commands,
	grids: Query<Entity, (With<VoxelCollider>, With<NodeBounds>, Without<WantedChunks>)>,
) {
	for entity in &grids {
		commands.entity(entity).insert(WantedChunks::default());
	}
}

fn apply_wanted_chunks(
	entity: Entity,
	want: FxHashSet<IVec3>,
	class: bevy::ecs::component::ComponentId,
	consumer: &mut PhysicsConsumer,
	instances: &mut TileInstances,
	wanted: &mut WantedChunks,
) -> bool {
	for &chunk in wanted.0.difference(&want) {
		let key = TileKey::new(chunk_region(chunk), 0);
		consumer.pending.remove(&(entity, key));
		instances.remove_class(key, class);
	}
	for &chunk in want.difference(&wanted.0) {
		let key = TileKey::new(chunk_region(chunk), 0);
		consumer.pending.insert((entity, key));
		instances.add_class(key, class);
	}
	wanted.0 = want;
	!wanted.0.is_empty()
}

/// Non-static bodies request every present chunk of their collider grids;
/// static bodies request only chunks intersecting an overlapping dynamic grid's AABB.
pub fn request_collision_chunks(
	scene: SceneQuery<With<VoxelCollider>>,
	dynamic_bodies: Query<Entity, (With<RigidBody>, Without<IsStatic>)>,
	rigid_bodies: Query<Has<IsStatic>, With<RigidBody>>,
	grids: Query<&NodeBounds, With<VoxelCollider>>,
	class: ComponentIdFor<OccupancyTileClass>,
	mut consumers: Query<&mut PhysicsConsumer>,
	mut grid_states: Query<(&mut TileInstances, &mut WantedChunks), With<VoxelCollider>>,
	mut active_grids: Local<FxHashSet<Entity>>,
) {
	let Ok(mut consumer) = consumers.single_mut() else { return };

	let mut desired: FxHashMap<Entity, FxHashSet<IVec3>> = FxHashMap::default();
	let mut static_partners: FxHashMap<Entity, (Transform, SmallVec<[(Vec3, Vec3); 4]>)> = FxHashMap::default();

	// Pass 1: dynamic colliders want all chunks; query SceneQuery for overlapping static colliders.
	for body in &dynamic_bodies {
		let Some(body_tf) = scene.world_transform(body) else { continue };
		scene.walk_subtree(body, body_tf, |grid_entity, grid_world_tf| {
			let Ok(bounds) = grids.get(grid_entity) else { return };
			desired.entry(grid_entity).or_default().extend(chunks_in(bounds.region()));

			let local_bounds = (bounds.region().min().as_vec3(), bounds.region().end().as_vec3());
			let dyn_aabb = aabb_of_transformed_aabb(&grid_world_tf, local_bounds.0, local_bounds.1);
			scene.overlap_box(&grid_world_tf, local_bounds, |partner_grid, partner_tf| {
				let Some((partner_body, _)) = scene.find_ancestor(partner_grid, |e| rigid_bodies.contains(e)) else { return };
				if !rigid_bodies.get(partner_body).is_ok_and(|is_static| is_static) { return; }
				let entry = static_partners.entry(partner_grid).or_insert_with(|| (partner_tf, SmallVec::new()));
				entry.1.push(dyn_aabb);
			});
		});
	}

	// Pass 2: compute intersecting chunks on overlapping static collider grids.
	let chunk_half = Vec3::splat(CHUNK_SIZE as f32 * 0.5);
	for (static_grid, (grid_tf, partners)) in static_partners {
		let Ok(bounds) = grids.get(static_grid) else { continue };
		let grid_affine = grid_tf.compute_affine();
		let grid_inv_affine = grid_affine.inverse();
		let chunk_world_half: Vec3 = (grid_affine.matrix3.x_axis.abs() * chunk_half.x
			+ grid_affine.matrix3.y_axis.abs() * chunk_half.y
			+ grid_affine.matrix3.z_axis.abs() * chunk_half.z)
			.into();

		// Local chunk-space region covering every partner AABB. The grid may be
		// rotated, so take the AABB of the inverse-transformed partner corners.
		let mut cmin = IVec3::splat(i32::MAX);
		let mut cmax = IVec3::splat(i32::MIN);
		for (pmin, pmax) in &partners {
			for corner in aabb_corners(*pmin, *pmax) {
				let chunk = (grid_inv_affine.transform_point3(corner) / CHUNK_SIZE as f32).floor().as_ivec3();
				cmin = cmin.min(chunk);
				cmax = cmax.max(chunk);
			}
		}

		let Some(partner_region) = NonZeroRegion::from_min_max(chunk_origin(cmin), chunk_origin(cmax)) else { continue };
		let Some(region) = bounds.region().intersection(partner_region) else { continue };
		let want = desired.entry(static_grid).or_default();
		for chunk in chunks_in(region) {
			let local_center = chunk_origin(chunk).as_vec3() + chunk_half;
			let world_center = grid_affine.transform_point3(local_center);
			let chunk_box = (world_center - chunk_world_half, world_center + chunk_world_half);
			if partners.iter().any(|p| overlap(chunk_box, *p)) {
				want.insert(chunk);
			}
		}
	}

	// Pass 3: diff against last tick only for active or newly desired grids.
	let class_id = class.get();
	let mut next_active = FxHashSet::default();
	for entity in active_grids.drain() {
		let want = desired.remove(&entity).unwrap_or_default();
		let Ok((mut instances, mut wanted)) = grid_states.get_mut(entity) else { continue };
		if apply_wanted_chunks(entity, want, class_id, &mut consumer, &mut instances, &mut wanted) {
			next_active.insert(entity);
		}
	}
	for (entity, want) in desired {
		let Ok((mut instances, mut wanted)) = grid_states.get_mut(entity) else { continue };
		if apply_wanted_chunks(entity, want, class_id, &mut consumer, &mut instances, &mut wanted) {
			next_active.insert(entity);
		}
	}
	*active_grids = next_active;
}

pub fn remove_stale_collision_requests(
	grids: Query<(), With<VoxelCollider>>,
	mut consumers: Query<&mut PhysicsConsumer>,
) {
	let Ok(mut consumer) = consumers.single_mut() else { return };
	consumer.pending.retain(|(grid, _)| grids.get(*grid).is_ok());
}

pub fn receive_collision_tiles(
	mut ready: MessageReader<TileClassReady>,
	class: ComponentIdFor<OccupancyTileClass>,
	mut consumers: Query<&mut PhysicsConsumer>,
) {
	let Ok(mut consumer) = consumers.single_mut() else { return };
	for ready in ready.read() {
		if ready.class == class.get() {
			consumer.pending.remove(&(ready.entity, ready.tile_key));
		}
	}
}

pub fn collision_tiles_ready(consumers: Query<&PhysicsConsumer>) -> bool {
	consumers.single().is_ok_and(|consumer| consumer.pending.is_empty())
}
