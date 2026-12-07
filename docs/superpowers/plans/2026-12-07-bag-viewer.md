# Bag viewer implementation plan

Goal: run a responsive offline Qt viewer of one or more ROS 2 MCAP/rosbag2 sources, with synchronized camera and point-cloud inspection and no source modifications.

1. Establish isolated uv environment and the ROS 2 bridge, test source discovery and timeline logic.
2. Implement independent ROS bag adapters with timestamp seek and nearest camera/cloud selection, preserving header versus record timestamps and explicit gaps.
3. Build a Qt application with bag and topic selection, playback/seek, camera images, GPU cloud display and worker-thread decoding; handle cancellation/stale results.
4. Verify with synthetic timeline tests and real SSD recordings, including multiple bags, headless GUI and read-only inputs. Document use and limitations.

Architecture reference: docs/architecture-draft.md. Calibration and review are explicitly deferred.
