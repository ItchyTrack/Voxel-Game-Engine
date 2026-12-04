# Voxel Sources

Voxel sources as Bile nodes.

- Every `VoxelSource` gets its own node (`VoxelSourceNode`). `VoxelData` and `VoxelPresence` are gathered from every
  source that serves the requested grid. Each source passes the chunks it owns.
- `VoxelOwnership` holds which source owns each chunk. Generators own the chunks of their grids until they are
  transferred, the store owns what was transferred to it.
- Edits are passed to the consumers as diffs (`VoxelEdit`).
- `StreamGatherer` collects the streamed parts of requests for consuming nodes.
