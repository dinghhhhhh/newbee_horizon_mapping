# 源码结构

怎么编译和启动见 [../README.md](../README.md)。分层见 [architecture.md](architecture.md)，读写细节见 [map_io.md](map_io.md)，节点接口见 [nodes.md](nodes.md)。

## 目录

```
navigation_map_server/
  include/navigation_map_server/
    map_io.hpp                      加载/保存 API、参数结构、状态码
    map_mode.hpp                    MapMode 与字符串互转
    map_server.hpp                  MapServer
    map_saver.hpp                   MapSaver
    costmap_filter_info_server.hpp  CostmapFilterInfoServer
  src/
    map_io.cpp                      YAML、GraphicsMagick、mode 转换
    map_mode.cpp                    trinary / scale / raw
    map_server/map_server.cpp       加载、发布、GetMap、LoadMap
    map_server/main.cpp             map_server 进程
    map_saver/map_saver.cpp         订话题并写盘
    map_saver/main_server.cpp       map_saver_server 进程
    map_saver/main_cli.cpp          map_saver_cli
    costmap_filter_info/            filter info 节点与进程
  launch/map_saver_server.launch.py
  test/                             单元测试、组件测试、样例地图
```

CMake 产出两个库：

| 库 | 内容 |
| --- | --- |
| `map_io` | `map_io.cpp` + `map_mode.cpp` |
| `map_server_core` | 三个 Lifecycle 节点 |

可执行文件链接 `map_server_core`。`map_io` 被 core 和外部调用方共用。

## 调用关系

加载：

```
MapServer::on_configure / loadMapCallback
  └─ loadMapResponseFromYaml
       └─ loadMapFromYaml
            ├─ loadMapYaml          解析 YAML
            └─ loadMapFromFile      读图、按 mode 转 occupancy、翻转
```

保存：

```
MapSaver::saveMapCallback / map_saver_cli
  └─ saveMapTopicToFile             临时订阅 OccupancyGrid
       └─ saveMapToFile
            ├─ checkSaveParameters
            └─ tryWriteMapToFile    画图像、写 YAML
```

`map_mode_from_string` / `map_mode_to_string` 被 YAML、SaveMap 请求和 CLI 共用。

## 关键类型

| 类型 | 位置 | 作用 |
| --- | --- | --- |
| `LoadParameters` | `map_io.hpp` | 一次加载所需的全部 YAML 字段 |
| `SaveParameters` | `map_io.hpp` | 一次保存的前缀、格式、阈值、mode |
| `LOAD_MAP_STATUS` | `map_io.hpp` | 加载结果，供服务映射 |
| `MapMode` | `map_mode.hpp` | 像素与 occupancy 的对应规则 |
| `MapServer` | `map_server.hpp` | 当前地图的持有者 |
| `MapSaver` | `map_saver.hpp` | 无状态存图器，地图来自话题 |

## 测试

`test/unit/test_map_io.cpp` 覆盖 YAML 解析和图像读写。`test/component/` 拉起节点测服务。样例图在 `test/testmap.*`。跑测试：

```bash
colcon test --packages-select navigation_map_server
```
