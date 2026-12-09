# Voxel Sources

Voxel sources as Bile nodes.

- Every `VoxelSource` gets its own node (`VoxelStoreSource`, `SdfSource`, etc.). `VoxelData` and `VoxelPresence` are
  gathered from every source that serves the requested grid. Each source passes the chunks it owns.
- `ChunkData` uses `bile_data::simple::ownership`: each source owns its own chunk ownership state (generators own
  their grids except chunks transferred away; `VoxelStoreSource` owns what was transferred to it), and Bile transfers
  chunks from the previous owner to `VoxelStoreSource` on edit.
- Edits are passed to the consumers as diffs (`VoxelEdit`).
- `StreamGatherer` collects the streamed parts of requests for consuming nodes.
