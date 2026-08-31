# DG-202604 machine-readable interface contracts

This directory turns the semantic rules in `docs/baseline/03_ros2_interfaces_tf_lifecycle.md`
into data that launch, lint, graph-audit, and evidence tooling can consume.

Files:

- `topic_manifest.yaml`: ROS graph Topic and RPC endpoints, type ownership, consumers/clients, and P1/P2/P3 transport bindings.
- `qos_profiles.yaml`: reusable QoS and application-freshness policies.
- `tf_authority.yaml`: frame-edge ownership, clock authority, and truth-isolation rules.
- `lifecycle_profiles.yaml`: managed-node responsibilities, dependency order, readiness effects, and profile deployment.
- `candidate_sources.yaml`: candidate publisher identity, profile placement, and allowed priority classes.
- `result_codes.yaml`: stable `domain + code` meanings, severity, retryability, and recovery policy.

`topic_manifest.yaml` is the complete BL-03 endpoint contract, while the current
`src/dg202604_interfaces` inventory is the first implementation batch. Every endpoint carries an
`implementation_status`: `IMPLEMENTED_P0` means its type is available in the initial interface
batch (or is a standard ROS 2 type), `IMPLEMENTED_P1` means a later P1 internal boundary has
been implemented and is available to the current runtime, and `DEFERRED_BATCH_2` means the
semantic contract is frozen but its custom IDL is intentionally deferred. Deferred endpoints
also name their reason and the gate that must create the type before a dependent node is
implemented. Interface inventory checks must require types only for implemented endpoints and
must report, rather than fail, declared deferrals.
The same implementation-status and transport-resolution rules apply to `rpc_endpoints`; their
`kind` selects `service_default` or `action_default`, and their authoritative server and allowed
clients are part of the contract rather than conventions hidden inside node code.

P2 raw sensor transport is explicit per logical flow. Standard ROS 2 `Image`, `CameraInfo`,
`PointCloud2`, `Imu`, and `Odometry` payloads travel from the PC simulator to J6 only through the
registered flow for that payload. Each sample must correlate to the bounded
`SensorSampleTiming` sidecar using the receiver-reconstructable key `(active transport session,
manifest endpoint id, payload header.stamp, payload header.frame_id)`. The active session must
come from the all-profile authoritative `session_manager`, never from the sidecar itself, and must
equal the sidecar `context.channel_session_id`; its `stream_id`, `source_stamp`, and
`source_frame_id` must match the remaining three values exactly. A key must be unique during the
200 ms association cache window, which starts when either half first arrives and is no shorter
than any payload/sidecar lifespan or hard-drop age. Cache residence never extends usability:
both halves are age-checked on arrival, pair formation, and consumption against the registered
80 ms camera/CameraInfo/point-cloud or 50 ms IMU/odometry hard-drop limit. Missing, late, duplicate, old-session,
zero-stamp, empty-frame, unequal, or ambiguous
keys reject the timing claim and the safety-critical sample; `sample_sequence` is sidecar audit
only and `device_sample_id` cannot be the sole key for a standard payload. Simulator truth, PC detections, localization, paths, and command
candidates are forbidden on these routes. The manifest records the BL-04 P95 and hard-drop age
budgets in the corresponding QoS profiles.

P2 session bootstrap is a separate control plane, not a side effect of a raw-sensor adapter.
Before session readiness, the only cross-host flows are the authoritative CLOSED/NEGOTIATING/
DEGRADED `TransportSessionState`, the two-phase `EstablishTransportSession` RPC, and quarantined
startup-proof packets that are never delivered to business consumers. The J6 `session_manager`
alone mints the profile-wide UUID. The PC `session_peer` confirms it over one atomically selected
DDS or vendor transport implementation, then waits for authoritative state before publishing
timing sidecars. Only manifest-designated periodic ingress flows participate in startup proof;
event-only ACK/diagnostic flows do not block READY. Any required binding reconnect rotates the
whole profile session, and RPC acceptance alone never grants motion readiness.

P0 evidence collection consumes the standard `diagnostic_msgs/DiagnosticArray` endpoint at
`diagnostics/raw` and directly audits graph, QoS, TF, configuration hashes, and fault-injection
events. The richer domain-owned `DiagnosticStateArray` remains `DEFERRED_BATCH_2`; the P0
evidence recorder does not depend on that deferred aggregator and raw diagnostics may not
replace its eventual fault ownership semantics.

All custom ROS types use the package name `dg202604_interfaces`. Names are relative to the
robot namespace except the ROS-defined `/clock`. The manifests do not authorize motion: a
vehicle command is executable only while `SystemReadiness`, `ExecutionAuthorization`, and
`SafetyPermit` are all fresh and the final command has not expired.

## Contract rules

1. `source_baseline` references are normative. A manifest change that alters their meaning
   requires a baseline change record.
2. Every implemented custom type must resolve in `dg202604_interfaces`; a deferred custom type
   must declare both `deferred_reason` and `target_gate`.
3. Every `qos_profile` reference must resolve in `qos_profiles.yaml`.
4. Every profile transport reference must resolve in `topic_manifest.yaml`.
5. A P2 logical flow selects exactly one of cross-host DDS or a vendor adapter. Both may not
   publish the same logical flow.
6. TF ownership is per edge, not per `/tf` Topic. No child frame may have two active parents or
   two active publishers in one profile.
7. `/clock`, ROS business time, and steady-clock watchdog time are separate. Application TTLs
   are measured from the receiver's local steady clock.
8. Lifecycle `Active`, system readiness, mission state, and safety permission remain independent.
9. Candidate priority is accepted only after `candidate_sources.yaml` binds the declared source
   to the active publisher identity and its one allowed priority class; priority never grants
   permission by itself.
10. Program branches use only registered `domain + code` pairs from `result_codes.yaml`; human
    detail text never changes the catalog meaning or recovery policy.
11. Until a replacement safety channel and its limits are frozen and independently validated,
    missing or stale hazard input always revokes readiness and safety permission and stops motion.
    A fresh valid hazard observation follows its registered severity/geometry policy; payload
    `DEGRADED` never converts a stale or missing stream into a fresh one.
12. Session bootstrap identities, nonces, authority epochs, binding-set hashes, two-phase
    confirmation, quarantined startup proof, and READY conditions are part of the interface
    contract. A vendor adapter may carry that contract but may not become its authority.

The numeric QoS values are `PROVISIONAL_P1` starting points from BL-04 v1.1-baseline. They must
be replaced by measured P1/P2/P3 values through the controlled parameter-change process.
The frozen BL-04 starting values include 20 ms SelectedVehicleCommand lifespan, 50 ms
AuthorizedVehicleCommand lifespan, 120 ms authorized origin-age cap, and 150 ms cleaning-command
deadline. Safety-critical localization, obstacle, and hazard streams also have explicit
application freshness caps so a missing stream has a deterministic readiness/permit effect.
