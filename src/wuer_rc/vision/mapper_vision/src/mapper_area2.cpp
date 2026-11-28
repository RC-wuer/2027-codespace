#include <rclcpp/rclcpp.hpp>
#include <cstdint>
#include <queue>
#include <set>
#include <unordered_map>
#include <vector>
#include <limits>
#include <cstdio>
#include <cmath>
#include <iostream>
#include <functional>
#include <rclcpp_components/register_node_macro.hpp>
#include <interfaces_vis/msg/detail_points_msg.hpp>
#include <interfaces_vis/msg/map_area2.hpp>
namespace mapper_vision {

// ============================================================
// 1. 常量 & 代价配置
// ============================================================
const int VIRTUAL_GOAL = 100;

struct CostConfig {
    int pick_before_enter = 50000;
    int pass_type1       = 10000;
    int pass_type2       = 10000;
    int pass_type3       = 5000;
    int pick_r2          = 10000;
    int exit_from_12     = 500;
    int pass_r1          = 10;
    int required_r2      = 2;
    int remote_pick      = 30000;  // 隔空取: 2 type1 + 1 type2
};
const CostConfig COST;

// ============================================================
// 2. 台阶高度表 (单位: mm, 待填入)
// ============================================================
// 每个台阶的固定高度, 索引 0-11 对应台阶 1-12
const float STEP_HEIGHT[12] = {
    400, 200, 400,   // 第一排 (台阶 1-3)
    200, 400, 600,   // 第二排 (台阶 4-6)
    400, 600, 400,   // 第三排 (台阶 7-9)
    200, 400, 200,   // 第四排 (台阶 10-12)
};

// ============================================================
// 3. 坐标参数 (单位: mm, 待填入实际值)
// ============================================================
// 绝对原点偏移 (你来填)
// 红队原点在绝对坐标系下的位置
const float ORIGIN_X_RED = 5600;
const float ORIGIN_Y_RED = -3000;
// 蓝队原点在绝对坐标系下的位置
const float ORIGIN_X_BLUE = 5600;
const float ORIGIN_Y_BLUE = -3000;

// 12个台阶中心的相对二维坐标 (x, y) — 以各自队原点为基准
const float STEP_CENTER[12][2] = {
    // 待填入
    {-1800, -1200}, {-1800, 0}, {-1800, 1200},
    {-600, -1200}, {-600, 0}, {-600, 1200},
    {600, -1200}, {600, 0}, {600, 1200},
    {1800, -1200}, {1800, 0}, {1800, 1200},
};

// 1类点到台阶中心的距离
const float TYPE1_DIST = 100;  // 待填入

// 2类点角点(21/22/23/24)到中心的距离, 20为中心点距离=0
const float TYPE2_DIST = 50;  // 待填入

// 3类点/4类点相对对应台阶中心的偏移量 (场外)
const float TYPE34_Y_OFFSET = 1200;  // 待填入

// ============================================================
// 4. 网格工具 (4行×3列, 0-indexed)
// ============================================================

/**
 * @brief 根据台阶索引计算行号
 *
 * @param id 台阶索引, 范围 0-11
 * @return int 行号 (0-3, 从第一排开始)
 */
inline int row_of(int id) { return id / 3; }

/**
 * @brief 根据台阶索引计算列号
 *
 * @param id 台阶索引, 范围 0-11
 * @return int 列号 (0-2, 从左开始)
 */
inline int col_of(int id) { return id % 3; }

/**
 * @brief 计算给定台阶的四邻域台阶索引
 *
 * @param id 台阶索引, 范围 0-11
 * @return std::vector<int> 相邻台阶索引列表 (上/下/左/右, 跳过边界外)
 */
std::vector<int> neighbors_of(int id) {
    std::vector<int> out;
    int r = row_of(id), c = col_of(id);
    if (r > 0) out.push_back((r - 1) * 3 + c);
    if (r < 3) out.push_back((r + 1) * 3 + c);
    if (c > 0) out.push_back(r * 3 + (c - 1));
    if (c < 2) out.push_back(r * 3 + (c + 1));
    return out;
}

/**
 * @brief 构建 R2 方块在位掩码
 *
 * 将 map 中值为 2 (R2方块) 的台阶位置对应 bit 置 1
 *
 * @param map 场地地图, 值: 2=R2方块, 1=R1方块, 0=空地, -1=不可通行
 * @return uint16_t 低12位中 R2 位置为 1 的掩码
 */
uint16_t build_r2_mask(const std::vector<int> &map) {
    uint16_t mask = 0;
    for (int i = 0; i < 12 && i < (int)map.size(); i++)
        if (map[i] == 2) mask |= (1u << i);
    return mask;
}

/**
 * @brief 计算 uint16_t 中置位数量
 *
 * @param v 输入值
 * @return int 置位数
 */
inline int popcount16(uint16_t v) { return __builtin_popcount(v); }

// ============================================================
// 4. 点位体系
// ============================================================
// 1类点: 每台阶 4 个, ID = dir (0=前12点, 1=右, 2=后, 3=左, 顺时针)
//        step_idx 由 DetailStep::step_idx 携带, 不编码进 ID
//        10=前, 11=右, 12=后, 13=左
//
// 2类点: 每台阶 5 个, 仅用于同一台阶内的移动
//        20=中心, 21=FR(右上), 22=BR(右下), 23=BL(左下), 24=FL(左上)
//
// 3类点: 31/32/33, 场外入场点 (台阶 0/1/2 外侧)
//
// 4类点: 41/42/43, 场外离场点 (台阶 9/10/11 外侧)

/**
 * @brief 方向 → 1类点 ID
 *
 * @param dir 方向: 0=前, 1=右, 2=后, 3=左 (顺时针)
 * @return int 1类点 ID: 10=前, 11=右, 12=后, 13=左
 */
inline int type1_id(int dir) { return 10 + dir; }

/**
 * @brief 1类点 ID → 方向 (反向查 dir)
 *
 * @param id 1类点 ID, 范围 10-13
 * @return int 方向: 0=前, 1=右, 2=后, 3=左
 */
inline int type1_dir(int id)  { return id - 10; }

/**
 * @brief 角点 → 2类点 ID
 *
 * @param corner 角点编号: 0=中心, 1=FR(前右), 2=BR(后右), 3=BL(后左), 4=FL(前左)
 * @return int 2类点 ID: 20=中心, 21=FR, 22=BR, 23=BL, 24=FL
 */
inline int type2_id(int corner) { return 20 + corner; }

/**
 * @brief 台阶索引 → 3类点 ID (场外入场点)
 *
 * 仅第一排台阶 (索引 0/1/2) 有对应入场点
 *
 * @param step_idx 台阶索引, 范围 0-2
 * @return int 3类点 ID (31/32/33), 无效返回 -1
 */
int type3_for_step(int step_idx) {
    if (step_idx >= 0 && step_idx <= 2)
        return 31 + step_idx;  // 31:step0, 32:step1, 33:step2
    return -1;
}

/**
 * @brief 台阶索引 → 4类点 ID (场外离场点)
 *
 * 仅第四排台阶 (索引 9/10/11) 有对应离场点
 *
 * @param step_idx 台阶索引, 范围 9-11
 * @return int 4类点 ID (41/42/43), 无效返回 -1
 */
int type4_for_step(int step_idx) {
    if (step_idx >= 9 && step_idx <= 11)
        return 41 + (step_idx - 9);  // 41:step9, 42:step10, 43:step11
    return -1;
}

/**
 * @brief 根据点位类型/ID/所属台阶计算实际二维坐标
 *
 * 坐标系: 前=+x, 左=+y, 右=-y, 后=-x
 * 读取全局 STEP_CENTER / TYPE1_DIST / TYPE2_DIST / TYPE34_Y_OFFSET
 *
 * @param point_type 点位类型: 1=1类点, 2=2类点, 3=入场点, 4=离场点
 * @param point_id   点位编号 (10-13 / 20-24 / 31-33 / 41-43)
 * @param step_idx   所属台阶索引 (0-11), 3/4类点通过 point_id 推算
 * @param is_red     true=红队, false=蓝队 (选择原点偏移)
 * @param x          输出: x 坐标 (mm)
 * @param y          输出: y 坐标 (mm)
 */
void compute_point_coords(int point_type, int point_id, int step_idx, bool is_red, float &x, float &y)
{
    switch (point_type) {
    case 1: {  // 1类点: dir 0=前(+x) 1=右(-y) 2=后(-x) 3=左(+y)
        if (step_idx < 0 || step_idx >= 12) { x = y = 0; return; }
        float cx = STEP_CENTER[step_idx][0];
        float cy = STEP_CENTER[step_idx][1];
        int dir = type1_dir(point_id);
        switch (dir) {
        case 0: x = cx + TYPE1_DIST; y = cy;             break;  // 前 +x
        case 1: x = cx;             y = cy - TYPE1_DIST; break;  // 右 -y
        case 2: x = cx - TYPE1_DIST; y = cy;             break;  // 后 -x
        case 3: x = cx;             y = cy + TYPE1_DIST; break;  // 左 +y
        }
        break;
    }
    case 2: {  // 2类点: 20=中心, 21=FR(前右), 22=BR(后右), 23=BL(后左), 24=FL(前左)
        if (step_idx < 0 || step_idx >= 12) { x = y = 0; return; }
        float cx = STEP_CENTER[step_idx][0];
        float cy = STEP_CENTER[step_idx][1];
        switch (point_id) {
        case 20: x = cx;                        y = cy;                        break;
        case 21: x = cx + TYPE2_DIST;           y = cy - TYPE2_DIST;           break;  // FR +x,-y
        case 22: x = cx - TYPE2_DIST;           y = cy - TYPE2_DIST;           break;  // BR -x,-y
        case 23: x = cx - TYPE2_DIST;           y = cy + TYPE2_DIST;           break;  // BL -x,+y
        case 24: x = cx + TYPE2_DIST;           y = cy + TYPE2_DIST;           break;  // FL +x,+y
        }
        break;
    }
    case 3: {  // 3类点: 位于对应台阶后方(-x)场外
        int s = point_id - 31;  // 31→0, 32→1, 33→2
        if (s >= 0 && s < 3) {
            float cx = STEP_CENTER[s][0];
            float cy = STEP_CENTER[s][1];
            x = cx - TYPE34_Y_OFFSET;  y = cy;
        } else { x = y = 0; }
        break;
    }
    case 4: {  // 4类点: 位于对应台阶前方(+x)场外
        int s = point_id - 41 + 9;  // 41→9, 42→10, 43→11
        if (s >= 9 && s <= 11) {
            float cx = STEP_CENTER[s][0];
            float cy = STEP_CENTER[s][1];
            x = cx + TYPE34_Y_OFFSET;  y = cy;
        } else { x = y = 0; }
        break;
    }
    default: x = y = 0; break;
    }

    // 叠加队别原点偏移
    float ox = is_red ? ORIGIN_X_RED : ORIGIN_X_BLUE;
    float oy = is_red ? ORIGIN_Y_RED : ORIGIN_Y_BLUE;
    x += ox;
    y += oy;
}

/**
 * @brief 台阶 A 朝向相邻台阶 B 时, 位于 A 上的 1类点方向
 *
 * 方向定义: 0=前(十二点钟), 1=右(三点钟), 2=后(六点钟), 3=左(九点钟)
 *
 * @param step_a 当前台阶索引 (0-11)
 * @param step_b 相邻台阶索引 (0-11)
 * @return int step_a 朝向 step_b 的方向 (0-3)
 */
int facing_dir(int step_a, int step_b) {
    int ra = row_of(step_a), ca = col_of(step_a);
    int rb = row_of(step_b), cb = col_of(step_b);
    if (ra == rb) return (ca > cb) ? 1 : 3;   // 同行: 左/右
    else          return (ra > rb) ? 2 : 0;   // 同列: 后/前
}

/**
 * @brief 同一台阶内从 last_type1 走到 next_type1 经过的 2类点
 *
 * 仅在同一个台阶上的 1类点之间移动时调用, 计算中间经过的角点
 *
 * @param last_type1 起始 1类点 ID (10=前, 11=右, 12=后, 13=左)
 * @param next_type1 目标 1类点 ID
 * @return int 2类点 ID: 20=中心 (对面/相同), 21=FR (差1-右旋),
 *             22=BR, 23=BL, 24=FL (10-13 环绕)
 */
int type_2_point_calculate_function(int last_type1, int next_type1)
{
    int t2 = 20;
    if (std::abs(next_type1 - last_type1) == 1) {
        t2 = std::min(last_type1, next_type1) + 11;  // 10↔11→21 11↔12→22 12↔13→23
        return t2;
    } else if ((next_type1 == 10 && last_type1 == 13) ||
               (next_type1 == 13 && last_type1 == 10)) {
        t2 = 24;  // 10↔13 → FL
        return t2;
    } else {
        return t2;  // 20(中心) 对面/相同
    }
}

/**
 * @brief 计算1类点的偏航角 (度, -180~180)
 *
 * inner (面向台阶内): red=[180,90,0,-90], blue=交换 dir1/dir3
 * outer (面向台阶外): red=[0,-90,180,90], blue=交换 dir1/dir3
 *
 * inner 判定: 台阶内第一个1类点 (进入台阶), 或中间1类点的尾随副本.
 *
 * @param point_id  1类点ID (10=前,11=右,12=后,13=左)
 * @param is_inner  true=inner方向, false=outer方向
 * @param is_red    是否红队
 * @return float 偏航角 (度, -180~180)
 */
float compute_type1_yaw(int point_id, bool is_inner, bool is_red)
{
    int dir = type1_dir(point_id);  // 10→0, 11→1, 12→2, 13→3

    static const float red_inner[4] = {180, 90, 0, -90};
    static const float red_outer[4] = {0, -90, 180, 90};

    float yaw = is_inner ? red_inner[dir] : red_outer[dir];

    if (!is_red && (dir == 1 || dir == 3)) {
        int other = (dir == 1) ? 3 : 1;
        yaw = is_inner ? red_inner[other] : red_outer[other];
    }
    return yaw;
}

/**
 * @brief 两个偏航角的劣弧中点
 *
 * 差值 > 180 时走短弧方向, 如 180 和 -90 → (-180 + -90)/2 = -135
 *
 * @param yaw1 前一点偏航角 (度)
 * @param yaw2 后一点偏航角 (度)
 * @return float 劣弧中点 (度, -180~180)
 */
float compute_mid_yaw(float yaw1, float yaw2)
{
    float diff = yaw1 - yaw2;
    if (diff > 180.0f)       yaw1 -= 360.0f;
    else if (diff < -180.0f) yaw1 += 360.0f;

    float mid = (yaw1 + yaw2) / 2.0f;

    if (mid >= 180.0f)   mid -= 360.0f;
    if (mid < -180.0f)   mid += 360.0f;
    return mid;
}

// ============================================================
// 5. 核心数据结构
// ============================================================
/**
 * @brief Dijkstra 搜索状态: 机器人当前位置 + R2 收集进度
 *
 * type1_visits 和 r1_crossed_times 不参与 identity (仅计 cost, 不建图节点)
 */
struct State {
    int step_idx;            ///< 当前所在台阶索引 (0-11)
    uint16_t r2_remaining;   ///< 剩余未拾取的 R2 掩码
    int r2_collected;        ///< 已拾取 R2 数量 (0-2)
    int type1_visits;        ///< 累计 1类点访问次数 (仅用于 cost)
    int r1_crossed_times;    ///< 累计跨越 R1 次数 (仅用于 cost)

    bool operator==(const State &o) const {
        return step_idx == o.step_idx
            && r2_remaining == o.r2_remaining
            && r2_collected == o.r2_collected;
    }
};

/**
 * @brief State 的哈希仿函数, 用于 unordered_map
 */
struct StateHash {
    size_t operator()(const State &s) const {
        return std::hash<int>()(s.step_idx)
             ^ (std::hash<uint16_t>()(s.r2_remaining) << 1)
             ^ (std::hash<int>()(s.r2_collected) << 5);
    }
};

/**
 * @brief Dijkstra 路径中的一跳 (台阶级)
 */
struct PathStep {
    int from_step;           ///< 起始台阶索引
    int this_step;           ///< 目标台阶索引
    bool picked_r2_here;     ///< 此跳是否在该台阶拾取了 R2
};

/**
 * @brief Dijkstra 规划结果 (台阶级)
 */
struct PlanResult {
    bool valid = false;                    ///< 是否找到有效路径
    int total_cost = 0;                    ///< 路径总代价
    std::vector<PathStep> path_steps;      ///< 路径步骤序列
    std::vector<int> detail_r2;            ///< 需顺路拾取的 R2 台阶 (索引 0-11), 0=无 1=有
};

/**
 * @brief 点位级路径步骤 (发导航点用)
 *
 * 由台阶级路径展开而来, 每个 DetailStep 代表一个机器人需要到达的具体坐标点
 */
struct DetailStep {
    int action;     ///< 0:路过 1:抓取(上) 2:抓取(下) 3:前往台阶(上) 4:前往台阶(下) 5:抓取(上400) 6:抓取并前往台阶(上) 7:抓取并前往台阶(下)
    int point_type; ///< 点位类型: 1=1类点 2=2类点 3=入场点 4=离场点
    int point_id;   ///< 点位编号 (10-13 / 20-24 / 31-33 / 41-43)
    int step_idx;   ///< 所属台阶索引 (-1 表示非台阶点)
    float x, y;     ///< 实际坐标 (mm), 由 compute_point_coords 填入
    float yaw;      ///< 偏航角 (度, -180~180), 由 expand_to_detail 填入
    float height;   ///< 所在台阶高度 (mm), 查 STEP_HEIGHT 表
};

/**
 * @brief 点位级路径 (完整导航序列)
 */
struct DetailMap {
    std::vector<DetailStep> steps;  ///< 有序点位序列
};

// ============================================================
// 6. Dijkstra 路径规划器
//
// 在 4×3 台阶场地上搜索满足 R2 收集约束的最短路径:
//   - 从第一排入场 (31/32/33), 在第四排离场 (9/10/11)
//   - 必须收集 2 个 R2, 第一排有 R2 时至少拾取 1 个
//   - 路径可以"顺路拾取"相邻台阶的 R2, 剩余 R2 通过"隔空取"
// ============================================================
class DijkstraSearch {
public:
    /**
     * @brief Dijkstra 主入口: 规划 R2 收集路径
     *
     * @param map 场地地图 (大小=12), 值: 2=R2, 1=R1, 0=空地, -1=不可通行
     * @return PlanResult 路径结果 (台阶级)
     */
    PlanResult planpath(const std::vector<int> &map);

    /**
     * @brief 将台阶级路径展开为点位级 DetailMap
     *
     * 展开规则:
     *   - 入场: 3类点序列 → 1类点 (踏上台阶)
     *   - 场内: 每一跳展开为 [顺路拾取 → 2类点 → exit 1类点 → entry 1类点]
     *   - 离场: exit 1类点 → 4类点
     *
     * @param plan 台阶级路径
     * @param map  原始场地地图 (用于入场计算)
     * @param detail_r2 顺路拾取标记 (由 verify 产生)
     * @return DetailMap 点位级路径
     */
    DetailMap expand_to_detail(const PlanResult &plan, const std::vector<int> &map,
                               const std::vector<int> &detail_r2, bool is_red);

    /**
     * @brief 入场信息
     */
    struct EnterInfo {
        int cost;                          ///< 入场代价
        int r2_collected;                  ///< 入场阶段拾取的 R2 数量
        int required_r2_remaining;         ///< 还需拾取的 R2 数量
        std::vector<int> point_seq;        ///< 3类点序列 (如 {31,32} 或 {32})
        int pick_step;                     ///< 拾取 R2 的台阶索引, -1 表示未拾取
    };

    /**
     * @brief 计算入场策略: 从第一排 (台阶 0/1/2) 入场
     *
     * 修改入参 map, 去掉入场拾取的 R2
     *
     * 五种情况:
     *   - A: 1号有R2 → 直接从32取+入
     *   - B: 仅0号有R2 → 31取 → 32入
     *   - C: 仅2号有R2 → 33取 → 32入
     *   - D: 0和2都有R2 → 取31入
     *   - E: 第一排无R2 → 32入
     *
     * @param map 场地地图 (会修改)
     * @return EnterInfo 入场信息
     */
    EnterInfo compute_enter(std::vector<int> &map);

private:
    /// 优先队列条目
    struct PQEntry {
        int cost;           ///< 从起点到当前状态的累计代价
        State state;        ///< 当前状态
        bool operator>(const PQEntry &o) const { return cost > o.cost; }
    };

    /// 状态转移记录 (用于回溯)
    struct ActionRec {
        int step;                ///< 转移涉及的台阶
        bool picked_r2_here;     ///< 是否在此拾取了 R2
        int from_step;           ///< 来源台阶
    };

    // 结果暂存
    int best_cost_ = std::numeric_limits<int>::max();
    State best_state_;
    std::vector<PathStep> best_path_;
    std::vector<int> best_detail_;

    // Dijkstra 表
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> pq_;
    std::unordered_map<State, int, StateHash> dist_;
    std::unordered_map<State, State, StateHash> prev_;
    std::unordered_map<State, ActionRec, StateHash> action_;

    /**
     * @brief 根据 r2_remaining 掩码还原地图 (已取的 R2 变为 0)
     */
    std::vector<int> restore_map(const std::vector<int> &orig, uint16_t area2_mask, uint16_t r2_remaining);

    /**
     * @brief 找出路径上可"顺路拾取"的 R2 (路径台阶的邻域 R2)
     */
    std::vector<int> find_pickable(const std::vector<int> &cleaned, const std::vector<int> &path);

    /**
     * @brief 验证路径是否满足 R2 收集约束, 并输出可顺路拾取的 R2 列表
     *
     * @param[out] detail 12 元素数组, 1=该台阶 R2 可顺路拾取
     * @return true 满足约束
     */
    bool verify(const std::vector<PathStep> &path_steps,
                const std::vector<int> &map, std::vector<int> &detail,
                uint16_t area2_mask, uint16_t r2_remaining, int required_r2);

    /**
     * @brief 从目标状态回溯出完整台阶级路径
     */
    std::vector<PathStep> backtrack(const State &goal);
};

// ============================================================
// 6a. 入场计算
// ============================================================
DijkstraSearch::EnterInfo DijkstraSearch::compute_enter(std::vector<int> &map)
{
    EnterInfo info{};
    info.r2_collected = 0;
    info.required_r2_remaining = COST.required_r2;
    info.pick_step = -1;

    bool r2_at0 = (map[0] == 2);
    bool r2_at1 = (map[1] == 2);
    bool r2_at2 = (map[2] == 2);

    // 情况A: 1号台阶有R2 → 直接32取+入
    if (r2_at1) {
        map[1] = 0;
        info.pick_step = 1;
        info.r2_collected = 1;
        info.required_r2_remaining = COST.required_r2 - 1;
        info.point_seq = {32};
        info.cost = COST.pass_type3 + COST.pick_before_enter;
        return info;
    }

    // 情况B: 仅0号有R2 → 31取 → 32入
    if (r2_at0 && !r2_at2) {
        map[0] = 0;
        info.pick_step = 0;
        info.r2_collected = 1;
        info.required_r2_remaining = COST.required_r2 - 1;
        info.point_seq = {31, 32};
        info.cost = 2 * COST.pass_type3 + COST.pick_before_enter;
        return info;
    }

    // 情况C: 仅2号有R2 → 33取 → 32入
    if (r2_at2 && !r2_at0) {
        map[2] = 0;
        info.pick_step = 2;
        info.r2_collected = 1;
        info.required_r2_remaining = COST.required_r2 - 1;
        info.point_seq = {33, 32};
        info.cost = 2 * COST.pass_type3 + COST.pick_before_enter;
        return info;
    }

    // 情况D: 0和2都有R2, 1没有 → 试31和33, 同cost取31
    if (r2_at0 && r2_at2) {
        // 两者cost相同(都=60000), 按规则取31
        map[0] = 0;
        info.pick_step = 0;
        info.r2_collected = 1;
        info.required_r2_remaining = COST.required_r2 - 1;
        info.point_seq = {31, 32};
        info.cost = 2 * COST.pass_type3 + COST.pick_before_enter;
        return info;
    }

    // 情况E: 第一排无R2 → 32入
    info.point_seq = {32};
    info.cost = COST.pass_type3;
    return info;
}

// ============================================================
// 6b. 验证器
// ============================================================
std::vector<int> DijkstraSearch::restore_map(const std::vector<int> &orig,
                                              uint16_t area2_mask, uint16_t r2_remaining)
{
    std::vector<int> result = orig;
    for (int i = 0; i < 12; i++) {
        bool was = (area2_mask & (1u << i)) != 0;
        bool now = (r2_remaining & (1u << i)) != 0;
        if (was && !now) result[i] = 0;
    }
    return result;
}

std::vector<int> DijkstraSearch::find_pickable(const std::vector<int> &cleaned,
                                                const std::vector<int> &path)
{
    std::vector<int> pickable(12, 0);
    for (int i = 0; i < 12; i++) {
        if (cleaned[i] != 2) continue;
        for (int nb : neighbors_of(i)) {
            for (int s : path) {
                if (s == nb) { pickable[i] = 1; goto next; }
            }
        }
        next:;
    }
    return pickable;
}

bool DijkstraSearch::verify(const std::vector<PathStep> &path_steps,
                             const std::vector<int> &map, std::vector<int> &detail,
                             uint16_t area2_mask, uint16_t r2_remaining, int required_r2)
{
    std::vector<int> path;
    path.push_back(path_steps[0].from_step);
    for (auto &ps : path_steps) path.push_back(ps.this_step);

    std::vector<int> cleaned = restore_map(map, area2_mask, r2_remaining);
    std::vector<int> pickable = find_pickable(cleaned, path);

    int picked = 0;
    for (auto &ps : path_steps)
        if (ps.picked_r2_here) picked++;

    int p_cnt = 0;
    for (int v : pickable) if (v) p_cnt++;

    if (picked + p_cnt < required_r2) return false;

    detail.assign(12, 0);
    int need = required_r2 - picked;
    for (int i = 0; i < 12 && need > 0; i++) {
        if (pickable[i]) { detail[i] = 1; need--; }
    }
    return true;
}

// ============================================================
// 6c. 回溯
// ============================================================
std::vector<PathStep> DijkstraSearch::backtrack(const State &goal)
{
    std::vector<PathStep> result;
    State cur = goal;
    while (action_.count(cur)) {
        ActionRec act = action_[cur];
        result.push_back({act.from_step, act.step, act.picked_r2_here});
        cur = prev_[cur];
    }
    std::reverse(result.begin(), result.end());
    return result;
}

// ============================================================
// 6d. Dijkstra 主入口
// ============================================================
PlanResult DijkstraSearch::planpath(const std::vector<int> &map)
{
    // 搜索流程:
    // 1. 入场 → 确定初始状态 (step=1, 入场拾取的R2已扣除)
    // 2. Dijkstra 扩展: 纯移动 / 拾取+踏入
    // 3. 到达出口 (step=9或11) → 虚拟终点
    // 4. 虚拟终点处验证 → 计隔空取代价 → 选最优
    // 5. 回溯并返回 PlanResult
    // Reset
    best_cost_ = std::numeric_limits<int>::max();
    best_path_.clear();
    best_detail_.clear();
    pq_ = {};
    dist_.clear();
    prev_.clear();
    action_.clear();

    std::vector<int> working = map;

    // 入场 (修改 working map)
    EnterInfo enter = compute_enter(working);

    // 入场后再建 R2 mask
    uint16_t area2_mask = build_r2_mask(working);

    State init;
    init.step_idx = 1;
    init.r2_remaining = area2_mask;
    init.r2_collected = enter.r2_collected;
    init.type1_visits = 0;
    init.r1_crossed_times = 0;

    int init_cost = enter.cost;
    pq_.push({init_cost, init});
    dist_[init] = init_cost;

    while (!pq_.empty()) {
        PQEntry cur = pq_.top();
        pq_.pop();

        auto it = dist_.find(cur.state);
        if (it == dist_.end() || cur.cost > it->second)
            continue;
        if (cur.cost >= best_cost_)
            break;

        // 到达出口 → 创建虚拟终点
        if (cur.state.step_idx == 9 || cur.state.step_idx == 11) {
            int penalty = (cur.state.step_idx == 11) ? COST.exit_from_12 : 0;
            State vg = cur.state;
            vg.step_idx = VIRTUAL_GOAL;
            int vg_cost = cur.cost + penalty;
            auto vg_it = dist_.find(vg);
            if (vg_it == dist_.end() || vg_cost < vg_it->second) {
                dist_[vg] = vg_cost;
                prev_[vg] = cur.state;
                action_[vg] = {VIRTUAL_GOAL, false, cur.state.step_idx};
                pq_.push({vg_cost, vg});
            }
        }

        // 虚拟终点 → 验证 + 计隔空取代价
        if (cur.state.step_idx == VIRTUAL_GOAL) {
            if (cur.cost >= best_cost_) continue;

            std::vector<PathStep> path_steps = backtrack(cur.state);
            std::vector<int> detail;
            if (verify(path_steps, working, detail, area2_mask,
                       cur.state.r2_remaining, enter.required_r2_remaining)) {
                int remote = 0;
                for (int v : detail) if (v) remote++;
                int total = cur.cost + remote * COST.remote_pick;
                if (total < best_cost_) {
                    best_cost_ = total;
                    best_state_ = cur.state;
                    best_path_ = path_steps;
                    best_detail_ = detail;
                }
            }
            continue;
        }

        // 扩展邻居
        for (int nb : neighbors_of(cur.state.step_idx)) {
            if (working[nb] == -1) continue;  // Fake

            int block = working[nb];
            bool has_r2 = (block == 2) && (cur.state.r2_remaining & (1u << nb));

            // 情况1: 纯移动 (不能踏入未取的 R2)
            if (!has_r2) {
                State next = cur.state;
                next.step_idx = nb;
                next.type1_visits += 2;
                int add = 2 * COST.pass_type1 + COST.pass_type2;
                if (block == 1) { next.r1_crossed_times += 1; add += COST.pass_r1; }
                int nc = cur.cost + add;
                auto it1 = dist_.find(next);
                if (it1 == dist_.end() || nc < it1->second) {
                    dist_[next] = nc;
                    prev_[next] = cur.state;
                    action_[next] = {nb, false, cur.state.step_idx};
                    pq_.push({nc, next});
                }
            }

            // 情况3: 拾取+踏入
            if (has_r2 && cur.state.r2_collected < 3) {
                State next = cur.state;
                next.step_idx = nb;
                next.r2_remaining &= ~(1u << nb);
                next.r2_collected += 1;
                next.type1_visits += 2;
                int add = 2 * COST.pass_type1 + COST.pass_type2 + COST.pick_r2;
                if (block == 1) { next.r1_crossed_times += 1; add += COST.pass_r1; }
                int nc = cur.cost + add;
                auto it3 = dist_.find(next);
                if (it3 == dist_.end() || nc < it3->second) {
                    dist_[next] = nc;
                    prev_[next] = cur.state;
                    action_[next] = {nb, true, cur.state.step_idx};
                    pq_.push({nc, next});
                }
            }
        }
    }

    PlanResult result;
    result.valid = (best_cost_ < std::numeric_limits<int>::max());
    result.total_cost = best_cost_;
    result.path_steps = best_path_;
    result.detail_r2 = best_detail_;
    return result;
}

// ============================================================
// 6e. 台阶级路径 → 点位级路径展开
// ============================================================
DetailMap DijkstraSearch::expand_to_detail(const PlanResult &plan,
                                            const std::vector<int> &map,
                                            const std::vector<int> &detail_r2,
                                            bool is_red)
{
    DetailMap dm;
    if (!plan.valid || plan.path_steps.empty()) return dm;

    // ---- 入场阶段: 3类点序列 ----
    // 重新执行 compute_enter 来获取入场点序 (确定性, 无副作用)
    {
        std::vector<int> tmp = map;
        EnterInfo enter = compute_enter(tmp);

        printf("[enter] point_seq: ");
        for (int p : enter.point_seq) printf("%d ", p);
        printf("| pick_step=%d cost=%d\n", enter.pick_step, enter.cost);

        for (size_t i = 0; i < enter.point_seq.size(); i++) {
            int p = enter.point_seq[i];
            bool is_pick_point = (i == 0 && enter.pick_step >= 0);

            DetailStep ds;
            ds.point_type = 3;
            ds.point_id = p;
            ds.step_idx = p - 31;  // 31→0, 32→1, 33→2
            compute_point_coords(ds.point_type, ds.point_id, ds.step_idx, is_red, ds.x, ds.y);
            ds.height = 0;  // 3类点高度为0

            if (is_pick_point) {
                if (p == 32) {
                    ds.action = 6;  // 抓取并前往台阶(上) — 32既是入场点又是拾取点
                } else {
                    float h_step = STEP_HEIGHT[enter.pick_step];
                    if (h_step >= 400)      ds.action = 5;  // 抓取(上400)
                    else if (h_step >= 200) ds.action = 1;  // 抓取(上)
                    else                    ds.action = 0;
                }
            } else if (p == 32) {
                float h_target = STEP_HEIGHT[1];  // 32 入场目标为1号台阶
                if (h_target >= 200) ds.action = 3;  // 前往台阶(上)
                else                ds.action = 0;  // 平
            } else {
                ds.action = 0;  // 路过 (31/33 平移)
            }
            dm.steps.push_back(ds);
        }

        // 踏上1号台阶: 从32到1号台阶12号点 (back面)
        {
            DetailStep ds;
            float h1 = STEP_HEIGHT[1];
            if (h1 >= 200) ds.action = 3;  // 前往台阶(上)
            else           ds.action = 0;
            ds.point_type = 1;
            ds.point_id = 12;   // 1号台阶back面
            ds.step_idx = 1;
            compute_point_coords(ds.point_type, ds.point_id, ds.step_idx, is_red, ds.x, ds.y);
            ds.height = h1;
            dm.steps.push_back(ds);
        }
    }

    // ---- 场内的台阶序列 ----
    const auto &ps = plan.path_steps;

    int last_dir_in = 2;  // 踏上1号台阶的进入方向 (back, dir 2)
    auto det = detail_r2;  // 可变副本, 拾取后清零

    auto add_t2 = [&](int fid, int tid, int step, float h) {
        int t2 = type_2_point_calculate_function(fid, tid);
        DetailStep ds;
        ds.action = 0; ds.point_type = 2; ds.point_id = t2; ds.step_idx = step;
        compute_point_coords(ds.point_type, ds.point_id, ds.step_idx, is_red, ds.x, ds.y);
        ds.height = h;
        dm.steps.push_back(ds);
    };
    auto add_t1_pick = [&](int fid, int step, float h_from, float h_pick) {
        float d = h_pick - h_from;
        int a = 0;
        if (d >= 400)       a = 5;
        else if (d >= 200)  a = 1;
        else if (d <= -200) a = 2;
        DetailStep ds;
        ds.action = a; ds.point_type = 1; ds.point_id = fid; ds.step_idx = step;
        compute_point_coords(ds.point_type, ds.point_id, ds.step_idx, is_red, ds.x, ds.y);
        ds.height = h_from;
        dm.steps.push_back(ds);
    };

    for (size_t i = 0; i < ps.size(); i++) {
        int from = ps[i].from_step;
        int to   = ps[i].this_step;
        bool pick = ps[i].picked_r2_here;

        if (to == VIRTUAL_GOAL) break;

        int dir_out = facing_dir(from, to);
        int dir_in  = facing_dir(to, from);
        int t1_out  = type1_id(dir_out);   // from 台阶离开 1类点
        int t1_in   = type1_id(dir_in);    // to   台阶进入 1类点

        float h_from = STEP_HEIGHT[from];
        float h_to   = STEP_HEIGHT[to];
        float diff = h_to - h_from;

        int cur_face = type1_id(last_dir_in);  // 当前所在面

        // (a) 顺路拾取相邻R2 (在离开本台阶前)
        for (int nb : neighbors_of(from)) {
            if (nb == to) continue;            // 去往的目标台阶不算
            if (!det[nb]) continue;             // 无需拾取
            int pick_dir = facing_dir(from, nb);
            int pick_fid = type1_id(pick_dir);

            if (cur_face != pick_fid) {
                add_t2(cur_face, pick_fid, from, h_from);
                cur_face = pick_fid;
            }
            add_t1_pick(pick_fid, from, h_from, STEP_HEIGHT[nb]);
            det[nb] = 0;
        }

        // (b) 2类点: cur_face → 离开面
        if (cur_face != t1_out) {
            add_t2(cur_face, t1_out, from, h_from);
        }

        // (c) from 台阶离开 1类点
        {
            int a;
            if (pick) {
                if (diff >= 400)          a = 5;
                else if (diff >= 200)     a = 6;
                else if (diff <= -200)    a = 7;
                else                      a = 0;
            } else {
                if (diff >= 200)          a = 3;
                else if (diff <= -200)    a = 4;
                else                      a = 0;
            }
            {
                DetailStep ds;
                ds.action = a; ds.point_type = 1; ds.point_id = t1_out; ds.step_idx = from;
                compute_point_coords(ds.point_type, ds.point_id, ds.step_idx, is_red, ds.x, ds.y);
                ds.height = h_from;
                dm.steps.push_back(ds);
            }
        }

        // (d) to 台阶进入 1类点
        {
            int a;
            if (diff >= 200)          a = 3;
            else if (diff <= -200)    a = 4;
            else                      a = 0;
            {
                DetailStep ds;
                ds.action = a; ds.point_type = 1; ds.point_id = t1_in; ds.step_idx = to;
                compute_point_coords(ds.point_type, ds.point_id, ds.step_idx, is_red, ds.x, ds.y);
                ds.height = h_to;
                dm.steps.push_back(ds);
            }
        }

        last_dir_in = dir_in;
    }

    // ---- 离场: 最后台阶的10号点 → 4类点 ----
    {
        int last_step = -1;
        for (int i = (int)ps.size() - 1; i >= 0; i--) {
            if (ps[i].this_step != VIRTUAL_GOAL) {
                last_step = ps[i].this_step;
                break;
            }
        }
        if (last_step >= 0) {
            float h_last = STEP_HEIGHT[last_step];
            int cur_face = type1_id(last_dir_in);

            // 顺路拾取相邻R2 (离场前)
            for (int nb : neighbors_of(last_step)) {
                if (!det[nb]) continue;
                int pick_dir = facing_dir(last_step, nb);
                int pick_fid = type1_id(pick_dir);

                if (cur_face != pick_fid) {
                    add_t2(cur_face, pick_fid, last_step, h_last);
                    cur_face = pick_fid;
                }
                add_t1_pick(pick_fid, last_step, h_last, STEP_HEIGHT[nb]);
                det[nb] = 0;
            }

            // 2类点: cur_face → front面10
            if (cur_face != 10) {
                add_t2(cur_face, 10, last_step, h_last);
            }

            // 离开1类点: 10号点
            {
                int a = (h_last >= 200) ? 4 : 0;
                DetailStep ds;
                ds.action = a; ds.point_type = 1; ds.point_id = 10; ds.step_idx = last_step;
                compute_point_coords(ds.point_type, ds.point_id, ds.step_idx, is_red, ds.x, ds.y);
                ds.height = h_last;
                dm.steps.push_back(ds);
            }

            // 4类点
            int t4 = type4_for_step(last_step);
            if (t4 > 0) {
                int a = (h_last >= 200) ? 4 : 0;
                DetailStep ds;
                ds.action = a; ds.point_type = 4; ds.point_id = t4; ds.step_idx = -1;
                compute_point_coords(ds.point_type, ds.point_id, ds.step_idx, is_red, ds.x, ds.y);
                ds.height = 0;
                dm.steps.push_back(ds);
            }
        }
    }

    // ============================================================
    // Yaw 计算 + 中间点插入 + Blue y 取反
    // ============================================================

    // Pass 1: type 3/4 → 0; type 1 → inner/outer 按 step 内位置决定
    //         台阶内第 0 个 1类点 = inner, 其余 = outer
    {
        int last_step = -1;
        bool first_t1_in_step = true;
        for (auto &ds : dm.steps) {
            if (ds.point_type == 3 || ds.point_type == 4) {
                ds.yaw = 0;
            } else if (ds.point_type == 1) {
                if (ds.step_idx != last_step) {
                    last_step = ds.step_idx;
                    first_t1_in_step = true;
                }
                bool is_inner = first_t1_in_step;
                ds.yaw = compute_type1_yaw(ds.point_id, is_inner, is_red);
                first_t1_in_step = false;
            }
        }
    }

    // Pass 1.5: 台阶内 ≥3 个 1类点时, 中间 1类点 (非首非尾) 后插入 inner 副本
    {
        std::vector<int> t1_indices;
        t1_indices.reserve(dm.steps.size());
        for (size_t i = 0; i < dm.steps.size(); i++) {
            if (dm.steps[i].point_type == 1) t1_indices.push_back(i);
        }

        // 按 step 分组, 每段连续同 step 的 1类点为一组
        size_t seg_start = 0;
        while (seg_start < t1_indices.size()) {
            size_t seg_end = seg_start;
            int cur_step = dm.steps[t1_indices[seg_start]].step_idx;
            while (seg_end + 1 < t1_indices.size() &&
                   dm.steps[t1_indices[seg_end + 1]].step_idx == cur_step) {
                seg_end++;
            }

            // 该段内 ≥3 个点: 中间点 (seg_start+1 .. seg_end-1) 各插入副本
            int count = static_cast<int>(seg_end - seg_start + 1);
            if (count >= 3) {
                // 从后往前插入, 避免索引偏移
                for (int k = static_cast<int>(seg_end) - 1; k > static_cast<int>(seg_start); k--) {
                    size_t idx = t1_indices[k];
                    DetailStep copy = dm.steps[idx];
                    copy.action = 0;
                    copy.yaw = compute_type1_yaw(copy.point_id, true, is_red);  // inner
                    dm.steps.insert(dm.steps.begin() + idx + 1, copy);
                }
            }
            seg_start = seg_end + 1;
        }
    }

    // Pass 2: type 2 (劣弧中点)
    //         前驱-后继校验: (1) 必须同台阶 (2) id 不能相同 (防尾随副本)
    for (size_t i = 0; i < dm.steps.size(); i++) {
        if (dm.steps[i].point_type != 2) continue;

        int step = dm.steps[i].step_idx;
        float yaw_prev = 0;
        int prev_id = -1;

        // 向前找最近的非 type2 点
        for (int j = static_cast<int>(i) - 1; j >= 0; j--) {
            if (dm.steps[j].point_type != 2) {
                yaw_prev = dm.steps[j].yaw;
                prev_id  = dm.steps[j].point_id;
                break;
            }
        }

        // 向后找最近的非 type2 点, 校验: 同台阶 + id 不同
        bool found = false;
        float yaw_next = 0;
        for (size_t j = i + 1; j < dm.steps.size(); j++) {
            if (dm.steps[j].point_type == 2) continue;

            // 校验1: 必须同台阶
            if (dm.steps[j].step_idx != step) break;  // 跨台阶, 停止搜索

            // 校验2: id 不能相同 (跳过尾随的 inner 副本)
            if (dm.steps[j].point_id == prev_id) continue;

            yaw_next = dm.steps[j].yaw;
            found = true;
            break;
        }

        if (found) {
            dm.steps[i].yaw = compute_mid_yaw(yaw_prev, yaw_next);
        } else {
            dm.steps[i].yaw = yaw_prev;  // 无法取中值, 沿用前一朝向
        }
    }

    // Blue team: y 取反
    if (!is_red) {
        for (auto &ds : dm.steps) {
            ds.y = -ds.y;
        }
    }

    return dm;
}

// ============================================================
// 7. 测试
// ============================================================
void test_mapper(bool is_red)
{
    std::vector<int> map = {2, 2, 2, 2, 0, 1, -1, 0, 1, 1, 0, 0};
    //                      0  1  2  3  4  5  6  7  8   9 10 11

    DijkstraSearch search;
    PlanResult result = search.planpath(map);

    printf("=== Mapper Test ===\n");
    printf("Map: ");
    for (int v : map) printf("%d ", v);
    printf("\nValid: %d\n", result.valid);
    printf("Total cost: %d\n", result.total_cost);
    printf("Path steps: %zu\n", result.path_steps.size());

    for (size_t i = 0; i < result.path_steps.size(); i++) {
        printf("  %zu: %d -> %d, picked=%d\n",
               i, result.path_steps[i].from_step,
               result.path_steps[i].this_step,
               result.path_steps[i].picked_r2_here);
    }

    // R2 拾取汇总
    {
        // 先跑入场，得到入场拾取 + 入场后地图
        std::vector<int> working = map;
        auto enter = search.compute_enter(working);  // working 被修改

        // 收集路径经过的台阶
        std::set<int> path_steps_set;
        path_steps_set.insert(result.path_steps[0].from_step);
        for (auto &ps : result.path_steps) path_steps_set.insert(ps.this_step);

        // 收集直接拾取 (入场 + Dijkstra路径)
        std::vector<int> picked_r2;
        if (enter.pick_step >= 0) picked_r2.push_back(enter.pick_step);
        for (auto &ps : result.path_steps)
            if (ps.picked_r2_here) picked_r2.push_back(ps.this_step);

        // 路过白嫖 (使用入场后地图 working)
        std::set<int> passable;
        for (int s : path_steps_set) {
            for (int nb : neighbors_of(s)) {
                if (working[nb] == 2) {
                    bool already = false;
                    for (int p : picked_r2) if (p == nb) { already = true; break; }
                    if (!already) passable.insert(nb);
                }
            }
        }

        // 隔空取 (剩余的R2, 基于入场后地图)
        std::vector<int> remote;
        for (int i = 0; i < 12; i++) {
            if (working[i] != 2) continue;
            bool already = false;
            for (int p : picked_r2) if (p == i) { already = true; break; }
            if (already) continue;
            if (passable.count(i)) continue;
            remote.push_back(i);
        }

        printf("R2 picked: ");
        for (int p : picked_r2) printf("%d ", p);
        printf("\nR2 passable: ");
        for (int p : passable) printf("%d ", p);
        printf("\nR2 remote (隔空取): ");
        for (int r : remote) printf("%d ", r);
        printf("\n");
    }

    // 点位展开测试
    DetailMap dm = search.expand_to_detail(result, map, result.detail_r2, is_red);
    printf("\nDetail steps: %zu\n", dm.steps.size());
    for (size_t i = 0; i < dm.steps.size(); i++) {
        auto &ds = dm.steps[i];
        printf("  %zu: action=%d, type=%d, id=%d, step=%d, x=%.0f, y=%.0f, yaw=%.0f, h=%.0f\n",
               i, ds.action, ds.point_type, ds.point_id, ds.step_idx, ds.x, ds.y, ds.yaw, ds.height);
    }
    fflush(stdout);
}
/**
 * @brief 区域2 路径规划插件节点
 *
 * 订阅 /map/area2 (Map), 读取 is_red 参数
 * 调用 DijkstraSearch 规划 R2 收集路径, 展开为点位级路径
 * 发布 /mapper/detail_path (DetailPointsMSG)
 */
class MapperArea2 : public rclcpp::Node
{
private:
    /**
     * @brief 收到 /map/area2 消息时触发规划
     */
    void on_map(const interfaces_vis::msg::MapArea2::SharedPtr msg);

    rclcpp::Subscription<interfaces_vis::msg::MapArea2>::SharedPtr map_sub_;
    rclcpp::Publisher<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_points_pub_;

public:
    MapperArea2(const rclcpp::NodeOptions &options) : Node("mapper_area2", options)
    {
        this->declare_parameter<bool>("is_red", true);

        map_sub_ = this->create_subscription<interfaces_vis::msg::MapArea2>(
            "/map/area2", 10, std::bind(&MapperArea2::on_map, this, std::placeholders::_1));

        detail_points_pub_ = this->create_publisher<interfaces_vis::msg::DetailPointsMSG>(
            "/mapper/detail_path_area2",
            rclcpp::QoS(10).reliable().transient_local());
    }
};

/**
 * @brief 处理 /map/area2 消息: 规划 → 展开 → 发布点位路径
 *
 * @param msg 场地地图 (12个 int8): 2=R2, 1=R1, 0=空地, -1=不可通行
 */
void MapperArea2::on_map(const interfaces_vis::msg::MapArea2::SharedPtr msg)
{
    bool is_red = msg->is_red;

    std::vector<int> map(msg->map.begin(), msg->map.end());

    DijkstraSearch search;
    PlanResult result = search.planpath(map);

    if (!result.valid) {
        RCLCPP_WARN(this->get_logger(), "No valid path found");
        return;
    }

    DetailMap dm = search.expand_to_detail(result, map, result.detail_r2, is_red);

    interfaces_vis::msg::DetailPointsMSG out_msg;
    for (const auto &ds : dm.steps) {
        interfaces_vis::msg::DetailPoints dp;
        dp.area       = 2;
        dp.floor      = 0;
        dp.step       = ds.step_idx;
        dp.point_type = ds.point_type;
        dp.point_id   = ds.point_id;
        dp.rel_x      = ds.x;
        dp.rel_y      = ds.y;
        dp.rel_yaw    = ds.yaw * M_PI / 180.0;
        dp.action     = ds.action;
        dp.height     = static_cast<uint16_t>(ds.height);
        out_msg.detail_points.push_back(dp);
    }

    detail_points_pub_->publish(out_msg);

    RCLCPP_INFO(this->get_logger(),
        "Area2 path: %zu waypoints (team=%s, cost=%d)",
        out_msg.detail_points.size(),
        is_red ? "RED" : "BLUE",
        result.total_cost);
}

}  // namespace mapper_vision
RCLCPP_COMPONENTS_REGISTER_NODE(mapper_vision::MapperArea2)
