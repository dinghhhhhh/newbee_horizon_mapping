# 架构

Nav2 把“地图服务”拆成库和两个节点，而不是一个节点包办读写和发布。

```
                 yaml + 图像
                     │
                     ▼
                  map_io          文件 ↔ OccupancyGrid
                     │
          ┌──────────┴──────────┐
          ▼                     ▼
     map_server             map_saver
     加载、发布、换图         订话题、写盘
          │
          ▼
         /map  ──► costmap / planner / rviz
```

## 为什么拆

**`map_io` 不依赖节点。**  
加载、保存只是函数。`map_server`、`map_saver`、CLI、甚至外部 C++ 代码都可以直接调。以后换编码、多层地图或 costmap 存盘，可以换一套 IO，而不改服务接口。README 原文也写了这一点。

**加载和保存分开。**  
`map_server` 持有当前地图，负责对外提供。`map_saver` 不持有地图，收到存图请求后临时订阅一张 `OccupancyGrid` 话题。建图节点只要发 `/map`，saver 就能存，不必把地图塞进 saver 自己的成员变量。

**Lifecycle 管就绪顺序。**  
Nav2 整栈按 configure → activate 起来。`map_server` 在 configure 加载，在 activate 才发布。costmap 和 planner 可以等到地图节点 active 再启动。普通节点一 spin 就发图，系统没法表达“地图还没准备好”。

## 运行时数据

1. 启动：`yaml_filename` → `loadMapFromYaml` → 内存中的 `msg_`
2. activate：latched 发布 `/map`
3. 换图：`LoadMap` 再走一遍 `loadMapFromYaml`，成功后重新发布
4. 存图：`SaveMap` 或 CLI 订到一帧 `OccupancyGrid` → `saveMapToFile`

`GetMap` 是给不方便订话题的客户端准备的同步接口。日常导航订阅 `/map` 即可。

## 本包不管的事

- SLAM、定位、扫图
- PCD / 点云地图
- 路径规划、代价地图膨胀
- 进程编排。Lifecycle 切换由 `nav2_lifecycle_manager` 或人工完成

`costmap_filter_info_server` 是旁边的辅助节点：filter mask 仍是一张 OccupancyGrid，通常再起一个 `map_server` 实例来发布；info server 只告诉 costmap 这张 mask 该怎么解释。
