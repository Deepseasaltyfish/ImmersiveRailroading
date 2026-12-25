# IR 离线路网与 SimuRail：开发检查和接入边界

针对 MC 1.21.1、SimuRail `0.1.0+mc1.21.1+f608fa8`。**仅在隔离测试存档试车**。`ImmersiveRailroadingIntegration/src/simurail/java` 下的 `thirdparty.simurail` 随本地选项编入 IR，由 `CompatLoader` 在 SimuRail 存在时注册。没有新建 Create 路网，也没有改 IR 寻路和存档格式。

## 拓扑实验版

- 仅处理服务端主线程、原比例车辆、已加载的 IR 标准轨。冷启动通过 `getParentsAt` 查找附近父轨和端点出边，按距离及方向评分。停车后重载也能尝试找回非当前选中分支和有长度的 GAP；分支几何同分时优先当前选中路径。重合线路没有可持久化的入边信息，不能保证还原原路线。
- 直接使用 `pointsCache` 相邻样本加节点的物理偏移，不重建 Bézier，不重复计算 offset。每个端点沿自己的 `up()` 减去 `SimurailTracks.STANDARD_HEIGHT`（0.342578125 格），将 IR 轨顶换算为 SimuRail 基面。`SampleLocation.getLocation()` 保留双精度坐标，反向时交换节点。每段法向用两端法向之和与修正后的弦正交化；**仍是分段直弦，段内曲率为零**。
- 每根轮轴的临时段持有当前 IR 边及采样索引。`PhysicsBogeyAxle.updateTrack` 在接触有效时不再定期重新吸轨。离开当前弦按投影方向顺序走相邻样本，走到边界才调用 `OffWorldMovementTrack.nextLoadedEdge`。从外部进岔按实时状态走，分支出岔不重选；不锁整列车的进路。小于 `TrackNode.GAP_MIN_DIST` 的接缝只连拓扑，其余 GAP 按两端世界坐标过渡。单步最多尝试 64 次，边或几何失效、失去接触或无路时交还原生脱轨及延时重找。
- 混入仅对 IR 临时段跳过 Create 图匹配和 SimuRail 的 `segment` 存档，保留原生 `y_fixed`、`z_fixed` 和普通轨段存读。不要把旧版写出的普通 Create 直段当成可识别的 IR 数据。没有向 Create 注册路网，没有对接信号、站点、自动导航或离线刚体。暂不支持交叉轨和 IR 上直接右键装配。

## Sable 物理平台

- 只支持单位缩放下**同一个平台内部**的 IR 标准轨。车辆和承载轨道的平台必须是不同的刚体。沿用 SimuRail 的 `SubLevelUtil` 枚举地面和轮轴附近的候选平台，用 `logicalPose` 逆变换位置、方向、上向量，在各自存储坐标中按同一标准比较接触。跟随时使用原生 `trackAxleFrame`，返回的临时段保持 Plot 坐标，让原生约束绑定到平台并计算相对速度。平台整体运动不需要重建 IR 采样。
- 两端记住同一个平台对象；地块复用、移除、跨空间分支、离开 Plot 或母轨方块缺失时不继承原接触。不会为两个空间创建连接。地面与平台、两个平台之间即使肉眼对齐也不属于同一张拓扑。旧平台的道岔若仍有跨空间绝对子轨坐标，会拒绝该分支，不能仅靠更换包还原旧装配的变换。
- 可选 `PlotRegionMixin` 在 IR 原有区域刷新时，仅为上一周期被搜轨或跟随访问的平台收集已加载区块里的 IR 母轨区域（含跨区域长轨的起点）。没有持续请求时走 IR 原有卸载策略，不增加 Minecraft 区块票，不在物理步里读 `.irr`。冷启动若索引已卸载，可能需等待一次区域刷新和原生重新搜轨。承载平台上的轨道必须已由 IR 登记。

## Sable 原车、乘坐与道岔实验（plotfix）

- `ImmersiveRailroadingIntegration/src/sable` 是独立的 Sable 适配；当前用同一个实验构建选项打包，运行时 `requiredMods=["sable"]`，不引用 SimuRail。内置 `sable:retain_in_sub_level` 追加七类 IR 原车，不需再装单独的标签包。这不是把原车改造成刚体。
- UMC `EntityPool.checkProximity` 只在比较玩家距离时将平台上的 IR 原车投影到主世界坐标，包括已转离线的车辆。IR `Simulation` 的预测发送距离判断和 UMC `Packet.sendToObserving` 的收件范围使用同一变换。车辆实体、预测数据、车钩、存档、寻路和唤醒区块仍在 Plot 空间。该构建按 UMC `wheel-normal` 的实际方法和 IR 的玩家距离谓词注入，更新依赖或改动 `Simulation` 的 lambda 后需重新验证注入。
- 仅 IR 原车的 UMC 座位留在 Plot，真实乘客留在世界。上车时把乘客位置逆变换到车所在平台；原版骑乘挂点、UMC 每刻更新、读档恢复、下车、座位转站立时按 Sable 眼位支点投影，避免把玩家区块中心移进 Plot。IR 车内偏移、走动与换车计算仍在原空间；预测包的观察者也要投影，因为 UMC 乘坐时 `getPosition()` 可能返回车内逻辑位置。改动 `ModdedEntity.load`、`EntityRidableRollingStock.onTick` 后需复核 lambda 注入点。
- Sable 保留区不走 UMC `ChunkManager.flagEntityPos` 的普通区块保活。读旧档时在 `ChunkManager.lambda$setup$3` 从 `chunks.raw` 恢复记录前按 `SubLevelContainer.inBounds` 排除 Plot，避免五参数 `addRegionTicket` 在平台周围创建普通区块；地面记录和原有错误处理不变。不跳过关服保存。验证需连续进出同一存档两次，保留普通地面车辆和物理平台车辆，确认主世界正常退出、重进后两者仍能运行。
- 新装配的普通和多开道岔：在 Sable `moveBlocks` 复制母轨 NBT 时，用同一个 `AssemblyTransform` 转换 `subInfoPos`，在目标 `TileRail.load` 建图之前完成。相对 `parent` 不平移，未改原方块或离线文件。先测完整道岔的平移装配；不含任意旋转落地后的曲线重定向、已损坏存档修复或部分道岔单独搬运。
- 用新测试世界或副本，避免历史重复放车同时唤醒。静止平台上放一辆 IR 原车，等待数次实体池扫描，测试驶离、返回、退出重进。另用新建的完整道岔测试装配后两个方向过岔、扳岔与重进。先测静止平台上车、停留、车内走动、下车；再单人驾驶过岔，测试坐下后起立、移动平台转向和普通地面车辆。对照日志确认不再出现 `Cannot drop chunks in plot`。驾驶室射线交互、音效和真实刚体反馈尚未专门适配。

## 转盘与移车台

- `WorldData.updateTablePos` 保留台面路径对象，替换采样列表、拓扑节点和连接。轮轴持有旧采样时，只接受同一路径对象的新边，不按距离切换到相邻线路。GAP 必须仍有相同的有向连接和两端路径；拆除、替换、卸载或断开时按原失轨逻辑处理。
- 跟随台面不依赖车速。更新时唤醒车体，用 `getPartialPhysicsTick()` 在前后两次 IR 最终采样的世界坐标之间插值，只计算本轮轴用到的弦。最后一个子步直接使用新采样，释放旧列表。位姿由 SimuRail 关节带动，不传送车辆、不锁死纵向运动、不另存台面状态。
- 仅支持已加载的标准轨。先让所有轮轴完整驶入，停车后再动台，等台面与出口对正后再开车。没有增加对接联锁；跨缝时启动、改得很高的台速、强拉车体导致超出原生接触范围，都可能失轨。

## 碰撞对照实验

Sable 2.0.6 内置 Rapier 使用 `PhysicsColliderBlockGetter` 按 BlockState 烘焙碰撞箱，取不到 UMC 方块实体的实际高度。实验版不移除轨道方块的整体碰撞。通过 Sable 的方块碰撞回调，仅当车体有已启用的转向架、且至少一个轮轴正在该轨道所属空间（地面或同一平台）沿 IR 行驶时，过滤该空间内 `block_rail` / `block_rail_gag` 与车体的接触，不限于当前路线。其他平台的轨道仍参与碰撞。无法识别对方、独立车体、脱轨车辆、其他障碍及已有第三方回调不覆盖。没有改动原版实体碰撞或轮轴的附着/制动力。

服务端（单机为客户端）启动参数 `-Dir.simurail.railCollision=filter` 为默认；`observe` 仅记录碰撞，`off` 不挂接碰撞回调。切换需重启。检索日志 `[IR-SimuRail]`：`contact` 记录实际接触与过滤/保留次数（间隔汇总）；`lost` 为丢失 IR 接触，`turn` 为单步方向大幅变化，`slowdown` 为短时间内轴速骤降。后三者按轴限频，正常制动、手杖拖动也会触发，不等于已经确诊。

## 本地开发

在 IR 仓库根目录执行（替换为自己的 mods 目录）：

```powershell
$env:SIMURAIL_MODS_DIR = 'E:\path\to\mods'
.\gradlew.bat simurailFrameCheck remapJar
```

也可以仅本次传 `"-PsimurailModsDir=E:\path\to\mods"`。不设路径时不编译适配层，也不注册相关 Gradle 任务。启用后测试包为 `build/libs/ImmersiveRailroading-simurail-plotfix-*.jar`（不选 shadow 或 downgraded 中间产物），替代而非叠加普通 IR。`gradle/simurail.gradle` 按文件名后缀精确选择版本，允许中文前缀。嵌套 jar 在编译时提取到 `build/simurail/compile-libs`。仅加入 `compileOnly`，不进入 IR 的打包或运行配置；IDE 首次导入若没有嵌套类，先运行上述任务再刷新 Gradle。不要把整个 mods 目录加到 classpath。

| 本地文件 | 作用 |
| --- | --- |
| SimuRail 0.1.0+mc1.21.1+f608fa8 | 物理转向架、轮轴约束和找轨；声明需要 `sable` 和 `simulated` |
| Sable 2.0.6 | 子世界和刚体；编译时另取内嵌 Sable Companion |
| Create Aeronautics Bundled 1.3.2 | 此包中 `simulated` 的来源；编译只取内嵌 Simulated，不要求 Aeronautics 或 Offroad API |
| Create 6.0.10 | Simulated 的依赖，提供轨材、曲线和图；内含 Flywheel、Ponder、Registrate |

运行验证另用隔离实例。本地生成的 `build.gradle` 已从 NeoForge 21.1.216 改到 21.1.258（`irNeoForgeBuild` 可覆盖；重新运行 UMCSetup 后检查 `loader`），Create 要求 ≥21.1.219，Sable 和 Simulated 要求 ≥21.1.228，SimuRail Navigation 还要求 ≥21.1.248。目标包使用 21.1.258。不要在原实例同时安装 bundled 和单独提取的内嵌 jar。

可选对照组：RailX `0.2.0-build.18` 需 KotlinForForge ≥5.3（包内 5.13.0），RailxOmiyaPlus `1.0.16-astra0925.40` 要求该确切 RailX 版本，对 SimuRail 为可选兼容。Plus 修改曲线查找、道岔、图定位和直段高度偏移保存。SimuRail Navigation `0.3.0-alpha.62` 是导航附属，不是轮轴获取法向量的前置。

## 验证

`simurailFrameCheck` 对实际依赖运行 90 组正反向姿态、坡道变超高、法向高度变换、短弦精度、重复点、越界、反向索引、跨多个采样、非零和零长 GAP、循环保护检查。合成台面样本覆盖双向各一整圈共 7200 个子步、移车台平移、采样数变化、倒车、侧向脱离和对接 GAP。另用 Sable `Pose3d`、SimuRail `Frame3d` 和远端 Plot 坐标测试 360 组平移、旋转、坡度、超高及正反接触。`StockCheck` 验证原车可见性投影、360 组乘客眼位和上车逆变换、平台未就绪时的位置回退及单开、多开道岔 NBT 搬运往返。`HubCheck` 直接调用 IR 岔心选择逻辑，覆盖外部进岔、分支出岔、主线内部拆边、缺失分支和断开的外接轨。它们不启动游戏，不验证整个世界拓扑的构建和物理稳定性。

在隔离实例中替换旧 IR 包（不要共存）。确认启动日志有 `Registered experimental SimuRail finder ... (platforms)`。先用 Create 装配，移到 IR 上测试：

1. 水平直轨、坡道、变化超高和 offset，正反向检查轮面高度及抖动。
2. 相邻平行线和连续曲线，低速倒车及高速跨样本，检查是否跳线；测试非零接缝和重合端点。
3. 多开岔分别选直、第一和第二分支进岔；驶入分支后扳岔，再倒车出岔。不要在整列通过时扳岔，当前没有整车锁岔。
4. 分别停在曲线、非选中岔支和有长度的 GAP 上存读，观察首次附着。拆轨后检查解除约束，最后回归普通 Create 轨道的行驶及存读。
5. 先使用默认台速：停稳后转盘正反转、跨 0° 和掉头，移车台左右横移。对准另一条线后正向和倒车驶出。检查休眠车辆是否跟随、停车是否漂移、日志有无异常 `lost`。
6. 将完整直轨连同母轨、占位轨和平台一起物理化，先让平台稳定，再把**单独装配**的物理车放上去。确认服务端日志 `[IR-SimuRail] platform=` 同时出现世界位置与 Plot 位置。先静止、正反向行车，再平移、旋转、倾斜平台，最后验证同平台曲线、GAP、保存重进、拆除与地块复用。
