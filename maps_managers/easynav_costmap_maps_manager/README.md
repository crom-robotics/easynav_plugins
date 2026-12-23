# easynav_costmap_maps_manager

## Description

Maps Manager that maintains 2D costmaps (base and dynamic), supports filter plugins (such as inflation and obstacle filters), and exposes maps through ROS topics and NavState integration.

At the core of this stack lies the Costmap2D data structure. `Costmap2D` extends the binary occupancy grid into a graded cost representation with values in the range [0–255]:

- 0: Free space, no cost to traverse.
- 1–252: Gradual cost values, representing increasing difficulty or proximity to obstacles.
- 253: “Near obstacle” (inscribed obstacle) cost, traversal strongly discouraged.
- 254: Lethal obstacle, occupied cell.
- 255: Unknown space.

## Authors and Maintainers

- **Authors:** Intelligent Robotics Lab  
- **Maintainers:** Francisco Martín Rico <fmrico@gmail.com>

## Supported ROS 2 Distributions

| Distribution | Status |
|---|---|
| humble | ![humble](https://img.shields.io/badge/humble-supported-brightgreen) |
| jazzy | ![jazzy](https://img.shields.io/badge/jazzy-supported-brightgreen) |
| kilted | ![kilted](https://img.shields.io/badge/kilted-supported-brightgreen) |
| lyrical | ![lyrical](https://img.shields.io/badge/lyrical-supported-brightgreen) |
| rolling | ![rolling](https://img.shields.io/badge/rolling-supported-brightgreen) |

## Plugin (pluginlib)

- **Plugin Name:** `easynav_costmap_maps_manager/CostmapMapsManager`
- **Type:** `easynav::CostmapMapsManager`
- **Base Class:** `easynav::MapsManagerBase`
- **Library:** `easynav_costmap_maps_manager`
- **Description:** Maintains a Costmap2D instance and manages map loading, updates, and filtering operations.

---

## Parameters

### Plugin Parameters (namespace: `/<node_fqn>/easynav_costmap_maps_manager/CostmapMapsManager/...`)

| Name | Type | Default | Description |
|---|---|---:|---|
| `<plugin>.package` | `string` | `""` | Package name used to resolve relative map paths via `ament_index`. |
| `<plugin>.map_path_file` | `string` | `""` | Relative path (inside the package) to a ROS 1–style YAML map (with `image`, `resolution`, `origin`, etc.). |
| `<plugin>.filters` | `string[]` | `[]` | List of filter identifiers to be instantiated (see section below). |
| `<plugin>.<filter>.plugin` | `string` | `""` | Type of filter plugin (e.g., `easynav_costmap_maps_manager/InflationFilter`). |
| `<plugin>.map_capacity` | `int` | `16777216` | Largest map (bytes, one per cell plus the header) that is published on a topic or received: 1024 to 1 GiB. It is a limit, not a reservation: the topics take the size of the map. A larger map is still used and left in `NavState`, but not published on its topics (with a warning). |

---

### Filter Plugins

Each entry in `<plugin>.filters` defines a sub-namespace `<plugin>.<filter>` with at least the key `plugin`, plus any filter-specific parameters.

#### **ObstacleFilter**

- **Plugin Name:** `easynav_costmap_maps_manager/ObstacleFilter`
- **Type:** `easynav::ObstacleFilter`
- **Description:**  
  Detects occupied cells from input point clouds (`points` key in `NavState`) and marks them as `LETHAL_OBSTACLE` in the dynamic costmap.  
  The filter fuses incoming 3D points into the map frame, keeps those in the square around the robot (`update_distance`), downsamples them to the costmap resolution, filters out ground-level points (z below `min_height`, in the map frame), and sets corresponding cells to lethal cost. Additionally, it computes and stores bounding box (`ObstacleBounds`) of updated obstacles to enable efficient incremental inflation.

**Parameters:**

| Parameter | Type | Default | Description |
|---|---|---:|---|
| `<plugin>.<filter>.min_height` | `double` | `0.1` | Points lower than this (m, map frame) are the floor, not obstacles. Lower it for sensors mounted lower (e.g. a laser 0.095 m high). |
| `<plugin>.<filter>.update_distance` | `double` | `5.0` | Only points within this distance (m) of the robot, along x and along y of the map frame, update the map: a long-range sensor still marks just the robot's surroundings, and fewer points go through the pipeline. 0 or less: every point does. |

Downsampling resolution and frame fusion use the costmap's own resolution and `map` frame.

**NavState Keys:**

| Key | Type | Access | Description |
|---|---|---|---|
| `<sensor>` | `PointPerception` | **Read** | Point perceptions of the sensors in no group. |
| `robot_pose` | `nav_msgs/msg/Odometry` | **Read** (optional) | Centre of the square that updates the map (`update_distance`). |

The filter marks cells as `LETHAL_OBSTACLE` (254) in the map its maps manager is making (`CostmapLayers`), and leaves there the bounding box of the obstacles (`ObstacleBounds`) for the inflation. It writes nothing in `NavState`.

#### **InflationFilter**

- **Plugin Name:** `easynav_costmap_maps_manager/InflationFilter`
- **Type:** `easynav::InflationFilter`
- **Description:**  
  Expands obstacle information in the costmap by assigning graded costs around `LETHAL_OBSTACLE` cells based on distance. Uses a breadth-first wavefront propagation algorithm (distance bins) to efficiently inflate obstacles up to `inflation_radius`.  
  The filter reads both the base map and the dynamic filtered map, applies inflation to each, and merges results. If the `ObstacleBounds` of the update are known, inflation is restricted to the updated region for performance.

**Parameters:**

| Parameter | Type | Default | Description |
|---|---|---:|---|
| `<plugin>.inflation_radius` | `double` | `0.3` | Maximum inflation distance (m) from obstacles. Cells farther than this receive no inflation cost. |
| `<plugin>.inscribed_radius` | `double` | — | **Deprecated**: the robot's `system_node.robot_geometry.inscribed_radius`, used unless only this one is configured (with a warning). Radius of the inscribed zone (m). Cells within this distance of an obstacle are marked with high constant cost (`INSCRIBED_INFLATED_OBSTACLE`, value 253) before exponential decay begins. |
| `<plugin>.cost_scaling_factor` | `double` | `3.0` | Exponential decay rate controlling how quickly cost decreases with distance beyond the inscribed radius. Higher values produce steeper cost gradients. |

**NavState Keys:**

| Key | Type | Access | Description |
|---|---|---|---|
None: the filter works on the maps its maps manager gives it (`CostmapLayers`: the base map, the map in the making and the `ObstacleBounds` of the update).

**Cost Model:**  
Uses exponential decay: `cost = exp(-cost_scaling_factor * (distance - inscribed_radius)) * 253` for distances beyond inscribed radius.

### Example Configuration

```yaml
maps_manager_node:
  ros__parameters:
    map_types: [costmap]
    costmap:
      plugin: easynav_costmap_maps_manager/CostmapMapsManager
      package: my_maps_pkg
      map_path_file: maps/warehouse.yaml
      filters: [inflation, obstacles]
      inflation:
        plugin: easynav_costmap_maps_manager/InflationFilter
        inflation_radius: 0.3         # default in code
        cost_scaling_factor: 3.0      # default in code
      obstacles:
        plugin: easynav_costmap_maps_manager/ObstacleFilter
```

---

## Interfaces (Topics and Services)

### Subscriptions and Publications

| Direction | Topic | Type | Purpose | QoS |
|---|---|---|---|---|
| Subscription | `<node_fqn>/<plugin>/incoming_map` | `nav_msgs/msg/OccupancyGrid` | Input occupancy map used to update the dynamic map. | `depth=1, transient_local, reliable` |
| Publisher | `<node_fqn>/<plugin>/map` | `nav_msgs/msg/OccupancyGrid` | Publishes the base costmap when it changes. | `depth=1, transient_local, reliable` |
| Publisher | `<node_fqn>/<plugin>/dynamic_map` | `nav_msgs/msg/OccupancyGrid` | Publishes the dynamic (live) costmap in every cycle, while somebody reads it. | `depth=10, reliable` |

The incoming map and the requests to save the map are attended in the update of the maps manager (`<plugin>.freq`).

### Services

| Direction | Service | Type | Purpose |
|---|---|---|---|
| Service Server | `<node_fqn>/<plugin>/savemap` | `std_srvs/srv/Trigger` | Saves the current costmap(s) to disk. |

---

## NavState Keys

| Key | Type | Access | Notes |
|---|---|---|---|
| `map.base` | `Costmap2D` | **Write** | Base map (from YAML or `incoming_map`), set when it changes. A newer one somebody else left there is taken as the base map. |
| `map` | `Costmap2D` | **Write** | Finished dynamic map (base map plus filters), set by value once in every update. Never changed in place: the filters work on maps of the manager. |
| `map_time` | `crom::Time` | **Write** | Time of the dynamic map: that of the transforms the obstacles were fused with, or of the cycle. |

Readers use `nav_state.get<Costmap2D>("map")`: a reference to the map, not a copy, that holds still for their whole cycle.

---

## TF Frames

| Role | Transform | Notes |
|---|---|---|
| Publishes | — | This manager does not broadcast TF; costmaps use their internal `frame_id`. |

---

## License

Apache-2.0
