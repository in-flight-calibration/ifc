# IFC system diagram

## 1. Delay estimation


```mermaid
flowchart TB
    classDef input fill:#6aa84f,stroke:#274e13,color:#fff
    classDef manager fill:#e69138,stroke:#783f04,color:#fff
    classDef telemetry fill:#3d85c6,stroke:#073763,color:#fff

    camera([Camera stream]):::input
    autopilot([Autopilot telemetry]):::input

    horizon([Horizon detection])
    tracker([Feature tracker])
    delay([Delay estimator])
    manager([Calibration manager]):::manager
    bridge([MAVLink bridge])
    synchronizer([Telemetry synchronizer])
    stream([Stream telemetry]):::telemetry

    camera -->|video| horizon
    camera -->|video| tracker
    camera -->|video| stream
    autopilot -->|MAVLink| bridge
    bridge -->|attitude<br/>local_position| delay
    bridge -->|attitude<br/>local_position<br/>global_position| synchronizer
    horizon -->|horizon| tracker
    horizon -->|horizon| delay
    tracker -->|feature_matches| delay
    delay -->|flow<br/>horizon| manager
    manager -.->|calibration_results| synchronizer
    synchronizer -->|autopilot_telemetry| stream
    horizon -->|horizon| stream
    tracker -->|feature_matches| stream
    stream -->|stream_info| synchronizer
    stream -->|stream_info| manager
```

## 2. Camera orientation, intrinsics and distortion

```mermaid
flowchart TB
    classDef input fill:#6aa84f,stroke:#274e13,color:#fff
    classDef manager fill:#e69138,stroke:#783f04,color:#fff
    classDef telemetry fill:#3d85c6,stroke:#073763,color:#fff

    manager([Calibration manager]):::manager
    orientation(["Camera estimator"])
    stream([Stream telemetry]):::telemetry

    terrain([Terrain model])

    orientation -.->|camera_info| manager
    stream -->|stream_telemetry| orientation
    stream -->|stream_telemetry| terrain
    terrain -->|terrain| orientation
```
