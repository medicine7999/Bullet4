# Bullet 4 规格书

2026-12-06

Bullet4 是一个闭源的 CPU 刚体求解器，以 Box3D 为骨架、用 C++20 重写，作为一组节点跑在 Dynalink 里。全部数据按 SoA 存储、用单精度 float；断掉的约束只打标记、不删除；测试场景用 JSON 交换。

## 目标与范围

第一版要做的：凸体刚体（球、胶囊、盒、凸包、复合形状）、约束网络（glue、hard、soft、cone twist、hinge、slider、车轮、布娃娃）、约束断裂、休眠，以及 Dynalink 节点接入。约束类型和断裂语义参照 Houdini RBD Bullet 的功能，但不复用 Bullet 的代码。

第一版不做的：GPU、双精度、软体、布料、角色控制器、连续碰撞检测（放到第二版）、凹三角网格作为动态体（只能当静态碰撞体），也不追求与 Houdini Bullet 逐位一致。

## 参考实现

| 项目 | 语言 / 协议 | 在本项目里的用途 |
| --- | --- | --- |
| [Box3D](https://github.com/erincatto/box3d)（2026 年 6 月发布，alpha） | C17 / MIT | 骨架：SoA 求解数据、整数索引、图着色、宽 SIMD 接触求解与碰撞、多线程 |
| Box2D v3 与 [Solver2D](https://box2d.org/posts/2024/02/solver2d/) | C / MIT | 求解器选型依据（PGS、TGS_Soft、XPBD 等的对比） |
| Jolt Physics | C++17 / MIT | 约束类型接口、车辆、布娃娃、马达与限位的组织方式 |
| Dynalink ParticleSolver | C++20 / 私有 | 节点划分、operator 命名、SoA 加 capacity 与 count 的约定 |
| Houdini RBD Bullet | — | 功能清单与行为对照 |

图着色和 SoA 的出处见 [SIMD Matters](https://box2d.org/posts/2024/08/simd-matters/) 和 [SIMD for Collision](https://box2d.org/posts/2026/07/simd-for-collision/)。MIT 协议允许闭源使用和修改，唯一的义务是在发布物里保留 Box3D 和 Jolt 的版权声明与协议文本，例如放进一份 third_party_notices 文件。

## 开发路线

先做出可以独立运行的 C++20 求解器库，再把它接进 Dynalink 的节点图。

1. 移植：把 Box3D 从 C17 改写成 C++20，保留 SoA 布局、图着色、宽 SIMD 和多线程，补上本文列出的约束类型和断裂。
   1. 每个热循环都写成纯函数：输入几个数组、输出几个数组，不碰全局状态，不跳指针。这样既方便多线程分批，也方便单独测试。
   2. SIMD：Box3D 已有 AVX2 路径；9950X 支持 AVX-512，后期可以在接触求解里加一条 16 宽的路径。
2. 接入：在 dynalink_core 里新增 Bullet4 节点，走现有的 BackendBridge，具体见"Dynalink 对接"一节。

## 数据布局

所有数据按 SoA 存、用单精度 float，元素之间用 32 位整数索引互相引用，不用指针。每组数组沿用 ParticleSolver 的约定：预分配最大容量 capacity，另记当前数量 count。每个子步都要反复读写的热数据单独打包成紧凑数组；碰撞形状全局只存一份。因为是单精度，场景要放在原点附近，尺度控制在几公里以内。

| 数组组 | 内容 | 读写频率 |
| --- | --- | --- |
| 刚体状态 | p、q（朝向四元数）、v、w、invMass、局部惯量对角、shapeId、flags（静态 / 运动学 / 休眠） | 每帧 |
| 求解体 | 参与求解的刚体在本步的 v、w、dp、dq；所有静态体共用索引 0 的虚拟求解体 | 每个子步 |
| 约束行 | bodyA、bodyB、局部锚点 rA 与 rB、轴、下限 lo、上限 hi、软度参数、累计冲量 λ、颜色 | 每个子步 |
| 接触 | 形状对 → manifold（最多 4 个点）、法线、按特征 id 区分的接触点、法向与摩擦的累计冲量、颜色 | 每个子步 |
| 形状池 | 形状类型、参数、在顶点池和面池里的区间；复合形状存成子形状区间 | 只读 |
| 约束元数据 | 类型、强度、断裂阈值、所属 glue 簇、broken、impulse | 每帧 |

## 每步管线

DynaLink & substep 每帧调用 Bullet4 的单步更新 n 次（h = dt / n）。碰撞检测只在第 0 个子步做，其余子步复用同一批接触，即 Box2D v3 的 soft step 结构。方括号里是 operator 名，用动词命名，和 ParticleSolver 一致。

1. 第 0 个子步之前：
   1. [Sync] 读入几何一侧的变化：新增碎块、改过的约束、动画体的变换。
   2. [Detect] 宽相：更新 AABB，用排序法重建 LBVH 或做 refit，输出候选对。窄相：候选对生成 manifold，按特征 id 匹配上一步的接触点并继承冲量。
   3. [Color] 给新的接触和约束分配颜色，回收失效的；超出颜色上限的放进溢出组，串行求解。
2. 每个子步：
   1. [Force] 积分速度：v += h · (g + F / m)，再加阻尼。
   2. [Solve] 先 warm start，把累计冲量 λ 作用到速度上；再按颜色逐批求解，同色约束拆给多个线程，带位置修正偏置：Δλ = -(J·v + bias) / (J M⁻¹ Jᵀ)，λ = clamp(λ + Δλ, lo, hi)。
   3. [Integrate] 积分位置。
   4. [Relax] 去掉偏置再解一遍，消除偏置带来的多余速度。
3. 最后一个子步之后：
   1. [Restitute] 处理恢复系数，存下冲量给下一步的 warm start 和断裂判定。
   2. [Break] 断裂判定，见"断裂"一节。
   3. [Sleep] 休眠判定。

## 约束系统

除 glue 外，所有关节统一成一种 6 自由度约束：两个局部坐标系 frameA、frameB，3 个平移轴和 3 个转动轴各取一种模式：自由、锁死、限位、马达、弹簧。每个非自由的轴展开成一条约束行，所有类型共用同一个求解函数，不按类型分支。软度用刚度和阻尼比表达，不用 ERP、CFM 这类 Bullet 参数。

| 约束 | 平移 3 轴 | 转动 3 轴 | 说明 |
| --- | --- | --- | --- |
| Glue | 不走约束行 | 不走约束行 | 同一个 glue 簇的碎块并成一个复合刚体，断裂时再拆开 |
| Hard | 锁死 | 可选锁死 | 位置、旋转或全部锁死 |
| Soft | 弹簧 | 弹簧 | 参数为刚度、阻尼比、静止长度 |
| Cone twist | 锁死 | 两个摆动轴用锥形限位，扭转轴用区间限位 | 布娃娃关节的基础 |
| Hinge | 锁死 | 两轴锁死，转轴限位或马达 | 门、铰链 |
| Slider | 一轴限位，另两轴锁死 | 锁死 | 活塞 |
| 车轮 | 悬挂轴弹簧加限位，另两轴锁死 | 转轴自由或马达，转向轴限位，第三轴锁死 | 专门的约束类型 |
| 布娃娃 | 由 cone twist 和 hinge 组合 | 同左 | 提供预设：骨架层级加关节限位 |

## 断裂

断掉的约束只打标记，不从数组里删除。每条约束带 broken（0 或 1）和 impulse（本步冲量）两个属性，求解时跳过 broken = 1 的约束。这样编号始终不变，在 Geometry Spreadsheet 里能直接看到哪条断了、断的时候受了多大的力。

1. 约束行：本步累计冲量 |λ| 换算成力 |λ| / dt，分别和线性阈值、扭矩阈值比较。
2. Glue：冲量随时间半衰累积，acc = acc · 0.5^(dt / halflife) + |λ|，acc 超过 strength 就断开。
3. Glue 簇拆分：断开后在剩余的 glue 边上做并查集，把簇重新分成连通块，每块生成一个新刚体，速度继承 v + w × r。
4. 断掉的约束从着色里撤掉，从下一步起不再参与求解。
5. broken 占比太高时，隔几帧压缩一次数组，做法同 ParticleSolver 的 Kill。

## Dynalink 对接

Bullet4 按 Dynalink 的两区结构拆成节点：碎块和约束网络在无状态的几何区生成，求解在有状态的 TimeInc 区完成，子步数由 DynaLink & substep 控制。结构照搬 ParticleSolver 与 Flock：一个求解器胶囊节点，外加几个可 Bypass 的配置节点，配置节点统一用 bullet4_ 前缀。

| 节点 | 区域 | 作用 |
| --- | --- | --- |
| geo.rigid_pieces | 几何 | 从碎块几何算出每块的凸包、质心、质量、惯量 |
| geo.constraint_network | 几何 | 按碎块邻接关系生成约束网络，带类型、强度等属性 |
| dyn.input | TimeInc | 第 1 帧的初始状态（现有节点） |
| dyn.bullet4_force | TimeInc | 重力、风、阻尼 |
| dyn.bullet4_constrain | TimeInc | 约束类型参数、软度、马达 |
| dyn.bullet4_break | TimeInc | 断裂阈值、glue 半衰时间 |
| dyn.bullet4（胶囊，显示名 Bullet4） | TimeInc | 单步更新，内部跑"每步管线"里的 operator |
| geo.fetch | 几何 | 把每块的 P、orient 转回几何，用于实例化显示（现有节点） |
| File cache | 几何 | 写盘，回放时不重算（现有节点） |

后端：Bullet4 编进 dynalink_core，由 luisa_cpp 后端调用，只用 CPU，不依赖 LuisaCompute 的 kernel；mock_cpp 后端登记这些节点类型，用来测调用顺序；python_local 后端按现有约定直接透传。新节点要同时加进 C++ 和 python_local 的 is_time_dependent 列表。

场景交换：碎块和约束网络用 JSON 读写。

## 验证

同样的输入、同样的线程数，必须得到逐位相同的输出；行为上与 Houdini RBD Bullet 对比宏观结果，包括断裂曲线、稳定性和能量。测试放进 tests/，和鱼群、粒子的测试一起跑。

| 场景 | 检查什么 |
| --- | --- |
| 10 层方块堆 | 堆叠是否稳定，10 秒后的漂移量（mm） |
| 20 层金字塔 | 图着色后的颜色数、每帧耗时 |
| 布娃娃滚楼梯 | 关节限位、有没有爆掉 |
| 四轮小车上坡 | 悬挂、马达、转向 |
| 地震破碎场景 | 几千块碎块加 glue：断裂数随时间的曲线、每帧耗时 |

## 里程碑

下周开始的第 1 周只做两件事：把 Box3D 跑通并读懂，把数据布局定下来。后面各周是预估。

- [ ] 第 1 周：编译并运行 Box3D 的 samples，锁定一个 commit；精读 solver 和 constraint_graph；写出 C++20 的 SoA 数据结构头文件
- [ ] 第 2 周：移植宽相、窄相和接触求解，让方块堆和金字塔稳定下来
- [ ] 第 3 周：实现 6 自由度约束行，覆盖 hard、soft、cone twist、hinge、slider
- [ ] 第 4 周：实现车轮约束、布娃娃预设、断裂和 glue 簇拆分
- [ ] 第 5 周：在 Dynalink 里加上 Bullet4 节点（schema、C++ 绑定、mock_cpp 登记、JSON 场景读写），做一个示例场景
- [ ] 第 6 周：跑验证场景；如果还有时间，加 AVX-512 路径

## 风险

| 风险 | 应对 |
| --- | --- |
| Box3D 还在 alpha，接口会变 | 锁定一个 commit，只挑有用的上游修复 |
| glue 密集的簇里，一个碎块连着很多约束，颜色不够用 | 溢出组串行求解；把溢出比例记为性能指标 |
| 与 Houdini 的行为细节对不上（碰撞边距、glue 半衰） | 按验证场景逐项校准 |
| 单精度在大场景里精度不够 | 场景尺度控制在几公里以内，靠近原点 |
