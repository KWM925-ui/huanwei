# dg202604_interfaces

This package contains the first bounded ROS 2 Humble interface baseline for
the DG-202604 sanitation vehicle. It intentionally contains no nodes, launch
files, simulator plugins, hardware protocol bytes, or algorithm code.

## Contract rules

- PC-SIL, J6-HIL, and real-vehicle profiles use the same domain interfaces.
- Optional values use an explicit `has_*` or validity field.
- Custom strings and sequences are bounded. Standard ROS messages keep their
  standard definitions.
- Command freshness carries both transport age and receiver-side validity.
  Derived commands may only reduce the remaining validity period.
- `SystemReadiness`, `ExecutionAuthorization`, and `SafetyPermit` are separate
  expiring leases.
- `SystemReadiness` copies the exact vehicle, work-device, and perception
  `CapabilityMetadata` snapshots used for its decision. A readiness producer
  must not set its backend-session or capability-verification summary true
  unless those instance IDs, session IDs, revisions, and configuration hashes
  still match the current authoritative capability and state streams.
- Capability level `DESIGN_ONLY` must never satisfy a `VERIFIED` readiness
  requirement.
- Runtime mode is evidence metadata only. Business logic must not branch on
  whether the producer runs on PC or J6.
- This revision has no segmentation-mask payload transport. Every producer
  must report `PerceptionCapabilities.outputs_mask=false` until a separate,
  observation-ID-keyed mask interface is reviewed and added.
- Work command acknowledgement never proves that cleaning succeeded.
  `CleaningVerification` is the only cleaning-result authority.
- Stable semantic target IDs are assigned only by the semantic target manager.
- `ExecuteMission.Result` carries bounded per-step results and bounded
  unfinished area/target records. Their structured `ResultCode` values, not
  free-text detail, are the stable reason authority for partial or failed work.

Every terminal mission result must contain one `MissionStepResult` for each
step that entered execution, keyed by the immutable plan's `step_id`; a step ID
must not occur twice. An `IncompleteMissionArea` is valid only when it has a
registered area ID or a valid boundary with at least three points. An
`IncompleteMissionTarget` requires a nonzero stable semantic target ID. All
incomplete records must use the mission map revision and a non-success stable
reason code.

All physical fields use SI units. Brush, suction, and spray intensity fields
are dimensionless values in the closed interval `[0, 1]`; a backend must reject
out-of-range or unsupported fields instead of silently clipping or ignoring
them. Signed vehicle speed must agree with the requested gear.

The custom bounds and enum values in this revision are part of the wire
contract. Changing a bound, field, or constant requires interface compatibility
review and, when incompatible, a new major interface type plus an adapter.

## Standard interfaces reused outside this package

Raw images, camera calibration, point clouds, IMU samples, odometry, occupancy
maps, paths, battery state, transforms, and lifecycle transitions should use
their standard ROS 2 interfaces. `SensorSampleTiming` adds auditable source and
receive time quality without changing standard sensor messages.

## Deferred interfaces

The following are deliberately outside this first package revision:

- full typed mission-plan DSL and plan-store actions/services;
- recognized speech and schedule management;
- navigation, coverage, target-cleaning, and map-management actions;
- segmentation-mask payload transport;
- custom energy and diagnostic aggregate messages when standard types suffice;
- all arm, end-effector, trajectory, and grasping interfaces.

See [INTERFACES.md](INTERFACES.md) for the generated interface inventory.

## Package tests

With `BUILD_TESTING=ON`, the package enables the standard ament lint suite and
a Python smoke test that imports and constructs the generated readiness and
mission-result types. These test dependencies are declared but are not
installed by this package.
