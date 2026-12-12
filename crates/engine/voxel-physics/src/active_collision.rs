use bevy::prelude::*;
use bile_scene::invert_unit_transform;
use bile_tiles::TileSceneQuery;
use voxel_query::OccupancyTileData;

use crate::collision::{Collision, Collisions, HalfCollision};
use crate::components::{IsStatic, RigidBody, VoxelCollider};
use crate::narrowphase::get_collisions_between_tiles;
use crate::transform_ext::TransformExt;

pub(crate) fn detect_collisions(
	mut collisions: ResMut<Collisions>,
	tile_scene: TileSceneQuery<With<OccupancyTileData>, With<VoxelCollider>>,
	dynamic_bodies: Query<Entity, (With<RigidBody>, Without<IsStatic>)>,
	rigid_bodies: Query<Has<IsStatic>, With<RigidBody>>,
	tiles: Query<&OccupancyTileData>,
) {
	let mut detected = Vec::new();
	let scene = tile_scene.scene();

	for body_a in &dynamic_bodies {
		let Some(body_tf_a) = scene.world_transform(body_a) else { continue };
		let Some(body_tf_a_inv) = invert_unit_transform(&body_tf_a) else { continue };

		scene.walk_subtree(body_a, body_tf_a, |grid_a, grid_tf_a| {
			let Some((lo_a, hi_a)) = tile_scene.root_bounds(grid_a) else { return };

			scene.overlap_box(&grid_tf_a, (lo_a, hi_a), |grid_b, grid_tf_b| {
				let Some((body_b, _)) = scene.find_ancestor(grid_b, |e| rigid_bodies.contains(e)) else { return };
				if body_b == body_a { return; }
				let Ok(is_static_b) = rigid_bodies.get(body_b) else { return };
				if !is_static_b && grid_b <= grid_a { return; }

				let Some(body_tf_b) = scene.world_transform(body_b) else { return };
				let Some(body_tf_b_inv) = invert_unit_transform(&body_tf_b) else { return };

				tile_scene.for_each_overlapping_tile_pair(grid_a, &grid_tf_a, grid_b, &grid_tf_b, |tile_a, key_a, tile_b, key_b| {
					let Ok(occ_a) = tiles.get(tile_a) else { return };
					let Ok(occ_b) = tiles.get(tile_b) else { return };
					if occ_a.tree.is_empty() || occ_b.tree.is_empty() { return; }

					let tile_origin_a = key_a.region.min();
					let tile_origin_b = key_b.region.min();
					let tile_tf_a = grid_tf_a * Transform::from_translation(tile_origin_a.as_vec3());
					let tile_tf_b = grid_tf_b * Transform::from_translation(tile_origin_b.as_vec3());
					let transform_a_in_b = tile_tf_b.inverse() * tile_tf_a;

					for contact in get_collisions_between_tiles(&occ_a.tree, &occ_b.tree, &transform_a_in_b) {
						let collision_1 = tile_tf_b * contact.0;
						let collision_2 = tile_tf_b * contact.2;
						detected.push(Collision {
							part1: HalfCollision {
								body_id: body_a,
								grid_id: grid_a,
								voxel_pos: tile_origin_a + contact.4.as_ivec3(),
								feature: contact.1,
								collision: collision_1,
								local_collision: body_tf_a_inv * collision_1,
							},
							part2: HalfCollision {
								body_id: body_b,
								grid_id: grid_b,
								voxel_pos: tile_origin_b + contact.5.as_ivec3(),
								feature: contact.3,
								collision: collision_2,
								local_collision: body_tf_b_inv * collision_2,
							},
						});
					}
				});
			});
		});
	}

	collisions.0 = detected;
}
