# person-tracker
The goal of this package is to track a person when they leave the camera's field of view and to recognize them when they come back.

*Versión en español: [README.md](README.md)*

Project developed in a computer with a *(GPU) NVIDIA RTX 4060* graphic processing unit, with the `oak_d_camera` by *Luxonis* and the *RPLIDAR* LiDAR.

## How it works
The system combines the camera and the LiDAR through several nodes:
- **DetectionTo3DfromDepthNode:** it receives the YOLO detections, lifts them to 3D using the depth image and transforms them to `odom`. It publishes on `/detections_3d_odom`.
- **ObjectProcessingNode:** it segments the LiDAR scan into objects and publishes their centers in `odom` on `/lidar_objects`.
- **PersonTrackerNode:** it fuses both sources. Only the camera creates entities (people) and the LiDAR updates them, also outside the camera's field of view, predicting their position from their velocity. It publishes on `/tracked_entities`.
- **TrackerDebugNode:** it publishes the RViz markers on `/debug/tracked_entities_markers`.
- I created an interfaces package that contains a specific message type for the detected and published entities.

**COMMANDS**
Activate `debug` to visualize the entities in RViz.
```bash
ros2 launch person_tracker person_tracker.launch.py debug:=true
```

## Branches
- **cambios-viejos:** backup of my original approach, where the LiDAR created one entity for every detected object.
- **main:** contains the current version, which I explain below.

## Troubleshooting
### Design problem
In my original approach (branch `cambios-viejos`) the nodes were connected like this:
- **ObjectProcessingNode:** it segmented the LiDAR scan and published the object centers on `/lidar_objects`.
- **LidarTrackerNode:** it tracked every LiDAR object. It created a new entity for every unassociated center, associated it in the next scans with the closest point (within 0.6 m), predicted its position from its velocity and deleted it after `max_misses` scans without seeing it. It published the entities on `/tracked_entities`.
- **DetectionTo3DfromDepthNode:** it lifted the YOLO detections to 3D in `odom` and published them on `/detections_3d_odom`.
- **PersonTrackerNode (`sensor_fusion`):** the idea was to synchronize `/tracked_entities` and `/detections_3d_odom` with `message_filters` (`ApproximateTime`) and decide which LiDAR entity was each person detected by YOLO. I never got to implement this node.

When testing it I realized this approach was not viable. The LiDAR also detects walls, chair legs, columns and separate legs, and in the bags it gave between 20 and 30 objects per scan. Since the LiDAR created an entity for each of them, there were so many entities being tracked at the same time, many of them very close to each other, that when associating by proximity the IDs kept switching all the time, and ghost points also appeared. With LiDAR IDs changing constantly, the fusion node could not know which entity was each person, so it made no sense to match them afterwards.

To solve it I changed the architecture: now only the camera creates entities, since only YOLO knows that something is a person, and the LiDAR only updates entities that already exist. LiDAR objects not associated with any entity are ignored.

## Other changes
Besides the architecture change, I made the following changes with respect to my original approach. I justified some of them by measuring with the bags in `bags/corrected_bags` and others by reasoning from problems I observed in them.

- **Global greedy association:** before, each entity, in order, took the closest free point, so the first one in the list could "steal" another entity's point. I created the `associate_closest` function, which computes all entity–point pairs within the margin, sorts them from closest to farthest and assigns them without repetition. It is used by the LiDAR (0.6 m margin) and by the camera (1.0 m).
- **The camera keeps alive an entity the LiDAR has lost:** if the camera sees a person whose entity has `misses > 0`, it sets the camera position and `misses = 0`. Otherwise, someone seen by the camera but not by the LiDAR (far away, next to another object or occluded by another person) was deleted after `max_misses` scans.

  I thought of this because I realized that the LiDAR only detects the legs (it is mounted very low) and in my bags, or at least in the tests without the robot, there were occlusions by chairs for example (half of the body). So it made no sense for people to be lost when the LiDAR loses them, since they are still tracked by the camera, which is more reliable than predicting their position again.

  To check whether this rule was needed, I ran the 9 bags with and without it (one run per version). Without the rule there were many more IDs than with it: 67 IDs in total without the rule against 38 with it.

  Without the rule: **[pruebas/regla_camara/sin_regla_1run.txt](pruebas/regla_camara/sin_regla_1run.txt)**

  With the rule: **[pruebas/regla_camara/con_regla_1run.txt](pruebas/regla_camara/con_regla_1run.txt)**

- **Velocity only between LiDAR positions:** I added the `position_from_lidar` field to compute the velocity only between two LiDAR positions. Subtracting a camera position from a LiDAR position produces false spikes, because each sensor has its own error.
- **Velocity filter:** I added an exponential moving average `v = velocity_alpha·v_measured + (1 − velocity_alpha)·v_previous`, with `velocity_alpha = 0.3` in `config/params.yaml`, which trusts the new velocity 30 % and the previous one 70 %. I did it this way because the velocity computed directly between two LiDAR positions sometimes had very large spikes, for example because of the flickering of some centroids, and with them the prediction went far from the person and the ID changed.

  To check whether the filter was needed, I ran the 9 bags with and without it (with `velocity_alpha = 1.0`, which is the same as not filtering), one run per version. Without the filter there were 49 IDs against 38 with it, and no bag improved without it.

  Without the filter: **[pruebas/media_velocidad/sin_media_1run.txt](pruebas/media_velocidad/sin_media_1run.txt)**

  With the filter: **[pruebas/media_velocidad/con_media_1run.txt](pruebas/media_velocidad/con_media_1run.txt)**

- **Prediction during occlusions:** before, I only predicted if the entity had been seen in the previous scan (`misses == 0`) and for less than 0.4 s, and when it was lost the velocity was set to 0. I had done it this way to avoid velocity jumps, but I solved them in another way with the exponential moving average (see the velocity filter). Besides, conceptually this made no sense for my approach, since the idea is to predict precisely when the person is not seen. Now I predict as long as the entity exists (`dt > 0`), the limit is set by `max_misses`, and the velocity is no longer set to 0.
- **Depth limit:** in `DetectionTo3DfromDepthNode`, besides invalid values, I now discard depths of 0, which mean a pixel without data, and I set a limit on the maximum depth. For now I chose 8 m because the bags were recorded in a room, but it can be changed depending on the scenario with the `max_depth` parameter. I added it so that an occasional camera depth error does not produce detections 30 m away or more. In the tests we can see an important improvement when the limit is added: 56 IDs without the limit against 38 with it.

  Without the limit: **[pruebas/limite_profundidad/sin_lim_1run.txt](pruebas/limite_profundidad/sin_lim_1run.txt)**

  With the limit: **[pruebas/limite_profundidad/con_lim_1run.txt](pruebas/limite_profundidad/con_lim_1run.txt)**

## Observations
- **The camera and the LiDAR arrive at different moments:** that is why I do not synchronize both sensors in the tracker, since waiting to have one message from each would leave the positions outdated. Each sensor updates the entities as soon as its message arrives. My hypothesis is that the camera detections arrive later because of the YOLO and depth processing.
- **Variation between runs:** results change from one run to another probably because YOLO's processing time is not always the same. To compare versions, each bag must be run several times.

## Parameters
- **max_dist:** it is the maximum distance between two consecutive scan points for them to belong to the same object. For now I have it at 0.3 because it gave better results than larger distances, where objects merge with each other.
- **max_misses:** it is the number of consecutive scans without seeing an entity after which it is deleted. I have it at 8 (about 0.7 s with the LiDAR at ~11.6 Hz). It is a bit low for now, but with higher values the entity lives longer without seeing the person and its prediction can get stuck to a static object.
- **min_obj_size and max_obj_size:** they are the minimum and maximum width, in meters, that a scan object must have to be published on `/lidar_objects`. Smaller ones are discarded as noise and larger ones as walls or objects that cannot be a person.
- **velocity_alpha:** it is the weight of the new velocity in the velocity filter.
- **max_depth:** it is the maximum depth, in meters, of a camera detection. Farther detections are discarded.

## Methodology
I have used several scripts in [scripts/eval](/scripts/eval) to evaluate the tracker with the bags:
- **[run_bags.sh](/scripts/eval/run_bags.sh):** it runs YOLO and the tracker on each bag, records the topics and at the end shows a table with the total number of IDs of each bag against the real number of people. It uses `ROS_DOMAIN_ID=77` to avoid interfering with other processes.

  **Examples:** it requires `yolo_ros` and `perception-study` (for the `mod_botsort.yaml` file) in the same workspace.

  - **Usage without keeping the recording** (only in a temporary directory):
    ```bash
    D=$(mktemp -d)
    [WS=<your_workspace>] [BAGS_DIR=<your_bags>] src/person_tracker/scripts/eval/run_bags.sh $D | tee table.txt
    ```

  - **Usage keeping the recording for later analysis with *ids.py*:**
    ```bash
    [WS=<your_workspace>] [BAGS_DIR=<your_bags>] src/person_tracker/scripts/eval/run_bags.sh <folder> | tee table.txt
    ```

- **[ids.py](/scripts/eval/ids.py):** it shows when and where each ID is born and dies, and in what percentage of scans the LiDAR saw it.

## Known limitations
- **Lost by both sensors:** if the camera and the LiDAR lose the person, they get a new ID when they come back.
- **Crossings outside the camera:** if the tracked person passes next to another standing person, or a static object, outside the camera's field of view, the ID can jump to it (bag `cruzar`).
- **Ghosts:** a one-off depth error can create an ID that disappears right away.

## Results
This is the file with the average number of IDs detected in each bag over 5 runs of the evaluation script: [resultados/resumen.txt](resultados/resumen.txt)

And here is a visual table of the content of this summary file:

| bag | people (ideal IDs) | mean | min | max |
|---|---|---|---|---|
| cruzar | 1 | 3.2 | 3 | 4 |
| duo_normal_mov | 2 | 2.6 | 2 | 3 |
| duo_partial_oclusion | 2 | 2.8 | 2 | 4 |
| duo_reid | 2 | 4.0 | 3 | 5 |
| duo_reid_cruzar | 2 | 7.6 | 7 | 8 |
| one_normal_mov | 1 | 1.0 | 1 | 1 |
| one_reid | 1 | 1.8 | 1 | 3 |
| trio_normal_mov | 3 | 8.4 | 7 | 10 |
| trio_partial_oclusion | 3 | 6.8 | 6 | 9 |
| **Total** | **17** | **38.2** | | |
