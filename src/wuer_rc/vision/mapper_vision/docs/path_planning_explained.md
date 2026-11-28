# mapper_vision 路径规划详解

> 基于 /home/ynr/ROS2_ws/wuer_rc/src/vision/mapper_vision 代码
> 存档于 2026/05/06

---

## 一、核心问题：代码如何理解二维空间？

**答：用 `idx / 3` 和 `idx % 3` 做代数映射。**

4×3 网格映射到一维数组：
```
       c=0       c=1       c=2
r=0   idx=0     idx=1     idx=2     后排
r=1   idx=3     idx=4     idx=5
r=2   idx=6     idx=7     idx=8
r=3   idx=9     idx=10    idx=11    前排
```

公式：
```cpp
idx = r * 3 + c;      // 二维 → 一维
r = idx / 3;          // 一维 → 行
c = idx % 3;          // 一维 → 列
```

代码里没有二维数组，只有 `std::vector<int8_t> blocks(12)`。所有"二维空间感"都靠这两个运算。

---

## 二、R2 拾取和 Fake 避开的实现

### 拾取 R2

R2 拾取是 Dijkstra 中的**状态转移**（不是物理动作）。状态里有一个 `r2_remaining` 位掩码（12位，每位代表一个台阶是否有R2）。

```cpp
// 拾取 = 位掩码清零 + 计数器+1
new_r2 &= ~(1 << back_step);   // 清除该位
new_collected++;                // 计数+1
```

三种拾取方式（不同代价）：

| 拾取方式 | 代价 | 含义 |
|----------|------|------|
| 入场时顺带拾取 | +10000 | 从3类点进入后排台阶，顺手拿R2 |
| 纯拾取不进入 | +10000 | 站在A上，取相邻台阶B的R2，但不踏入B |
| 拾取后进入 | +20000 | 取B的R2 + 踏入B（两步各10000） |

### 避开 Fake

**硬剪枝**，直接不生成 fake 台阶的边：

```cpp
// 入场阶段
if (blocks[back_step] == FAKE_ID) continue;

// 场内移动
if (blocks[step_j] == FAKE_ID) continue;
```

图结构中根本不存在 fake 节点，自然绕开。不需要在代价函数里惩罚。

---

## 三、最优路径的构建

### 三步：建图 → 搜索 → 回溯

#### 1. 建图（隐式）

没有显式边列表，运行时根据 `blocks` 和 `adjacency` 动态生成。

#### 2. Dijkstra 搜索

```cpp
// 优先队列（最小堆）按代价排序
std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> pq;

while (!pq.empty()) {
    PQEntry cur = pq.top(); pq.pop();
    if (cur.cost > best[cur.state]) continue;  // 已访问，跳过

    // 终点检测
    if (s.r2_collected == 3 && is_front_row(s.step_idx)) {
        // 找到了全局最优解
    }

    // 对每个邻居生成新状态
    for (每个邻居 step_j) {
        if (new_cost < best[ns]) {
            best[ns] = new_cost;
            prev_state[ns] = s;
            pq.push({new_cost, ns, ...});
        }
    }
}
```

状态 = `(step_idx, r2_remaining, r2_collected)`，约180个有效状态。

#### 3. 反向回溯

```cpp
State cur = best_goal;
while (action_rec.count(cur)) {
    ActionRec act = action_rec[cur];
    rev_path.push_back(act);
    cur = prev_state[cur];
}
std::reverse(rev_path.begin(), rev_path.end());  // 反转成正序
```

---

## 四、代价函数

```
total_cost = type1_visits × 10000 + r1_traversed × 1 + step10_exit_bonus × (-100)
```

权重阶梯式差异（10000 : 1 : -100）形成优先级层次：
- **首要**：最小化访问1类点数
- **次要**：避免R1台阶
- **tie-break**：偏好从10号台阶出场

---

## 五、为什么 Dijkstra 不存在局部最优陷阱？

Dijkstra 的核心保证：**当一个状态从优先队列弹出时，它的距离已经永久确定。**

原因：所有边权非负。不可能有一条绕远路再折回来的路径比已确定距离更短。

| 算法 | 局部最优风险 |
|------|------------|
| 贪心（最近邻） | 有 |
| A\*（启发式搜索） | 有（启发式不可容斥时） |
| **Dijkstra** | **无** |

你的代码 `-100` 只是终点奖励，不是边权。所有转移边都是 +10000 或 +1，非负，Dijkstra 正确工作。

---

## 六、涉及负边权怎么办？

**不能直接用 Dijkstra。**

如果真的出现负边权（比如经过某通道可以节省时间），需要换算法：

| 算法 | 能处理负边权 | 复杂度 |
|------|------------|--------|
| Bellman-Ford | ✅ | O(VE) |
| SPFA | ✅ | 均摊 O(E) |
| Dijkstra | ❌ | O(E log V) |

更好的做法：把"快速方式"和"慢速方式"建模为两条不同边权的边，而不是一条正边加一条负边。这样 Dijkstra 仍然适用。

---

## 七、二维空间移动如何遍历？

**分层解耦：Dijkstra 在一维台阶图上搜索，二维坐标事后展开。**

```
Dijkstra 搜索层（1D）              几何映射层（2D）
─────────────────────          ─────────────────────
状态: step_idx ∈ {0..11}       每个台阶有4种预定义点：
转移: step_i → step_j          Type1(边缘) Type2(内部)
                                Type3(入场) Type4(出场)
                                facing_dir(i,j) 告诉朝哪个方向
```

路径还原时，对每对 `(from_step, to_step)` 调用 `facing_dir()` 得到方向，再调用 `type1_point()` 算出实际坐标。

---

## 八、文件对应

| 文件 | 作用 |
|------|------|
| `mapper_vision.cpp` (200-480) | Dijkstra 搜索核心 |
| `mapper_vision.cpp` (185-197) | 邻接关系（建图） |
| `mapper_vision.cpp` (21-76) | 坐标计算（几何映射） |
| `mapper_vision.cpp` (83-92) | facing_dir（方向判断） |
| `mapper_vision.cpp` (453-477) | 路径回溯 |
| `logics.md` | 完整规则文档 |
