# 源码结构

怎么编译和启动见 [../README.md](../README.md)。分层见 [architecture.md](architecture.md)，地图文件和按需加载见 [pointcloud_map.md](pointcloud_map.md)，节点接口见 [nodes.md](nodes.md)。

## 目录

```
pointcloud_map_loader/
  src/
    pointcloud_map_loader_node.hpp/.cpp   PointCloudMapLoaderNode
    pointcloud_map_loader.hpp/.cpp        路径解析、整图合并、降采样、metadata 字典
    utils.hpp/.cpp                        YAML metadata、路径替换、区域重叠、读一块 PCD
    partial_map_loader.hpp/.cpp           按区域取块
    differential_map_loader.hpp/.cpp      相对缓存做增减
    selected_map_loader.hpp/.cpp          按 ID 取块；createMetadata
  config/pointcloud_map_loader.param.yaml
  launch/pointcloud_map_loader.launch.xml
  schema/pointcloud_map_loader.schema.json
  design/PointCloudMapLoader.node.yaml
  test/pointcloud_map_loader/             单元测试与节点测试
  test/pointcloud_map_loader_metadata_launch.test.py
```

头文件和实现对放在 `src/`，没有单独的 `include/` 目录。

CMake 产出库 `pointcloud_map_loader_node`，再注册组件并生成可执行文件 `newbee_pointcloud_map_loader`。

## 调用关系

启动：

```mermaid
flowchart TD
  node["PointCloudMapLoaderNode"] --> resolve["resolvePcdPaths"]
  node --> whole["PointcloudMapLoaderModule::createMapMessage"]
  whole --> load["loadPointcloudMap"]
  load --> down["downsamplePointcloud"]
  node --> dict["buildPcdMetadataDict"]
  dict --> yaml["loadPcdMetadata"]
  dict --> abs["replaceWithAbsolutePath"]
  node --> meta["createMetadata"]
  node --> mods["按开关构造 Partial / Differential / Selected"]
```

`downsamplePointcloud` 只在降采样整图打开时调用。

服务：

```mermaid
flowchart TD
  partial["PartialMapLoaderModule::createResponse"] --> area1["isGridWithinQueriedArea"]
  area1 --> cell["loadPointCloudMapCellWithId"]

  diff["DifferentialMapLoaderModule::createResponse"] --> planD["createDifferentialMapLoadPlan"]
  planD --> cell

  selected["SelectedMapLoaderModule::createResponse"] --> planS["createSelectedMapLoadPlan"]
  planS --> cell
```

`loadPointCloudMapCellWithId` 读一块 PCD，填 `cell_id` 和 xy 包围盒。三套服务共用它。

## 关键类型

| 类型 | 位置 | 作用 |
| --- | --- | --- |
| `PointCloudMapLoaderNode` | `pointcloud_map_loader_node.hpp` | ROS 节点，持有 publisher、service 和各模块 |
| `PointcloudMapLoaderModule` | `pointcloud_map_loader.hpp` | 整图 / 降采样整图 |
| `PCDFileMetadata` | `utils.hpp` | 一块地图的 min/max |
| `PartialMapLoaderModule` | `partial_map_loader.hpp` | 区域查询 |
| `DifferentialMapLoaderModule` | `differential_map_loader.hpp` | 差分查询 |
| `SelectedMapLoaderModule` | `selected_map_loader.hpp` | ID 查询 |
| `DifferentialMapLoadPlan` | `differential_map_loader.cpp` | 要加载的 ID、要删除的 ID |
| `SelectedMapLoadPlan` | `selected_map_loader.cpp` | 找得到的 ID、找不到的 ID |

namespace 一律是 `newbee::map_loader`。

## 测试

`test/pointcloud_map_loader/` 覆盖：

| 文件 | 内容 |
| --- | --- |
| `test_cylinder_box_overlap.cpp` | 圆柱与包围盒重叠 |
| `test_replace_with_absolute_path.cpp` | 文件名到绝对路径 |
| `test_load_pcd_metadata.cpp` | YAML 解析 |
| `test_pointcloud_map_loader.cpp` | 路径解析、单文件 metadata、合并、降采样 |
| `test_partial_map_loader.cpp` | 区域取块 |
| `test_differential_map_loader.cpp` | 新增块与 `ids_to_remove` |
| `test_selected_map_loader.cpp` | 按 ID 取块 |
| `test_pointcloud_map_loader_node.cpp` | 整图 latched、differential / partial 服务 |

`test/pointcloud_map_loader_metadata_launch.test.py` 检查关掉整图后 metadata 仍发布。

```bash
colcon test --packages-select pointcloud_map_loader
```
