# S10 Ultra optimization review

Base: feature/true-roi-deskew-v1 at 80fc635bceb4621b9977a6faf0cedb0ef82dd8ab. The three original branches remain unchanged.

## Changes
- Use floor for voxel indexing, world coordinates for adjacent voxel decisions, and byte flags for independent parallel residual writes.
- Compute radial/tangential LiDAR covariance without modifying the input point. Propagate covariance to world using J_l = R_WI R_IL and J_x = [-R_WI [q]_x, I], including pose cross covariance, at initialization, matching, and map insertion. Rotate world-frame covariance blocks during gravity alignment.
- LIO information-form update uses prior-whitened LLT solves and symmetric posterior; reject nonfinite/invalid updates. Inherited right-multiplicative manifold prior/reset approximation remains; VIO update is unchanged.
- Initialize propagation time, keep the right-side IMU sample without consuming it, clip and interpolate the IMU interval, verify coverage and gaps (50 ms maximum), reject invalid propagation, use matching interval inputs for deskew. Keep only the active measurement group.
- Retain 0.5 s of predicted trajectory and re-anchor it to the latest corrected state using rigid rotation, translation and velocity correction. This is an approximation for overlapping scans, not fixed-lag smoothing or bias-aware re-integration. Reject point times outside coverage instead of extrapolating. Strict ROI sidecar currently supported only in LIO-only mode; LIVO image cuts do not preserve it.
- Apply LiDAR time offset consistently, distinguish ROI group IDs by source frame, validate exposure metadata, and derive sequential L/H reference times from actual point times. Strict full-frame deskew uses actual latest point time rather than the fixed nominal frame duration.
- paper_M0/M2 explicitly disable strict ROI; paper_M1/M3 enable it. Mapping launch respects YAML unless the optional true/false override is supplied. Existing old M0-M4 configs and base nominal tuning are retained. OpenMP is required because the code calls omp_get_wtime unconditionally.
- New production-facing GTests cover actual ImuProcess propagation and deskew with nonzero extrinsics, right-boundary rejection, covariance finite differences, separate source-frame ROI IDs and invalid timestamp conversion.

## Remaining limitations
The overlapping reconstruction still reuses measurements across updates; first-appearance-only map insertion does not remove this correlation. Use sequential exposure mode for independent-update experiments; interleaved mode remains experimental and emits a warning. No claimed accuracy improvement. The physical meaning of driver timestamps/exposure start and the sensor noise and distance-exposure weight models require actual sensor data. The legacy clock-jump recovery, startup stationary assumption, point metadata backfill, full manifold covariance reset, and VIO optimization remain to be investigated. Timestamp conversion still originates from doubles in the inherited driver interface. The new history/gap constants and launch behavior require replay validation.

## Verification
Static source changes only at this stage. The ROS 2 build, GTests, bag replay, runtime benchmark and hardware test have not been executed in the editing environment. In an Ubuntu 22.04 / ROS 2 Humble workspace with the pinned vikit patch and dependencies:
```bash
colcon build --symlink-install --packages-select fast_livo --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --packages-select fast_livo --event-handlers console_direct+
colcon test-result --verbose
```
Verify the effective ROS parameters and replay the same bag with the original branch before drawing any experimental conclusion.
