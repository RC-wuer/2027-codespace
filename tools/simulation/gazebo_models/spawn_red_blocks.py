#!/usr/bin/env python3
"""在黄色区域随机生成红色地基块的辅助程序（不依赖 ROS，走 gztransport）

黄色区域坐标（世界坐标系，从 robocon_ground 网格提取）：
    x ∈ [-4.85, -3.65]，y ∈ [-0.6, 0.6]（跨中央隔板的 1.2m×1.2m 区域）
生成的块不会压在中央隔板（y=0，厚 0.05m）上，只会落在隔板某一侧。

用法（Gazebo 需已用 robocon_track.world 启动，本机默认 master 即可）：
    ./spawn_red_blocks.py -n 5                  # 随机生成 5 个
    ./spawn_red_blocks.py -n 3 --seed 42        # 固定种子（可复现）
    ./spawn_red_blocks.py -n 4 --size 0.35      # 自定义块边长
    ./spawn_red_blocks.py -n 4 --half red       # 只落在红方半场（y>0）
    ./spawn_red_blocks.py --clear               # 删除所有已生成的块
"""
import argparse
import os
import random
import subprocess
import tempfile

# ---- 场地常量 ----
YELLOW_X0, YELLOW_X1 = -4.85, -3.65
YELLOW_Y0, YELLOW_Y1 = -0.60, 0.60
DIVIDER_HALF = 0.025      # 中央隔板半厚
EDGE_MARGIN = 0.03        # 距黄色区边缘的安全边距
FACTORY_TOPIC = '/gazebo/robocon_world/factory'


def gz_env() -> dict:
    env = dict(os.environ)
    # 强制走本机回环, 避免 "multicast message: Network is unreachable" 刷屏
    env.setdefault('GAZEBO_IP', '127.0.0.1')
    return env


def block_sdf(name: str, size: float) -> str:
    """红色地基块 SDF：0.5kg，带惯性，可被机器人推动"""
    i = 0.5 * size * size / 6.0
    return f'''<sdf version="1.6">
<model name="{name}">
  <static>false</static>
  <link name="link">
    <visual name="v">
      <geometry><box><size>{size} {size} {size}</size></box></geometry>
      <material><ambient>0.9 0.05 0.05 1</ambient><diffuse>0.8 0 0 1</diffuse></material>
    </visual>
    <collision name="c">
      <geometry><box><size>{size} {size} {size}</size></box></geometry>
    </collision>
    <inertial>
      <mass>0.5</mass>
      <inertia><ixx>{i:.6f}</ixx><iyy>{i:.6f}</iyy><izz>{i:.6f}</izz>
      <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
    </inertial>
  </link>
</model>
</sdf>'''


def random_xy(size: float, half: str, rng: random.Random):
    hb = size / 2.0
    x = rng.uniform(YELLOW_X0 + hb + EDGE_MARGIN, YELLOW_X1 - hb - EDGE_MARGIN)
    if half == 'red':
        sign = 1.0
    elif half == 'blue':
        sign = -1.0
    else:
        sign = rng.choice((1.0, -1.0))
    y = sign * rng.uniform(DIVIDER_HALF + hb + EDGE_MARGIN,
                           YELLOW_Y1 - hb - EDGE_MARGIN)
    return x, y


def model_exists(name: str) -> bool:
    """用 gz model -i 检查实体是否真的插入成功"""
    r = subprocess.run(['gz', 'model', '-m', name, '-i'],
                       env=gz_env(), capture_output=True, text=True, timeout=20)
    return r.returncode == 0 and f'name: "{name}"' in r.stdout


def spawn_one(name: str, size: float, half: str, rng: random.Random) -> bool:
    x, y = random_xy(size, half, rng)
    z = size / 2.0 + 0.005
    sdf_oneline = ' '.join(block_sdf(name, size).split())
    msg = (f"sdf: '{sdf_oneline}'\n"
           f"pose {{ position {{ x: {x:.3f} y: {y:.3f} z: {z:.3f} }} "
           f"orientation {{ w: 1 x: 0 y: 0 z: 0 }} }}\n")
    # text protobuf 字符串不能跨行，SDF 已压成单行
    with tempfile.NamedTemporaryFile('w', suffix='.txt', delete=False) as f:
        f.write(msg)
        tmp = f.name
    try:
        # gz topic -p 是一次性发布：必须等发布者发现订阅者后再发，
        # 多网卡机器上发现可能要 1~3 秒，所以"发布->验证->重发"循环
        for attempt in range(1, 6):
            subprocess.run(['gz', 'topic', '-p', FACTORY_TOPIC, '-f', tmp],
                           env=gz_env(), capture_output=True, timeout=15)
            import time
            time.sleep(1.0)
            subprocess.run(['gz', 'topic', '-p', FACTORY_TOPIC, '-f', tmp],
                           env=gz_env(), capture_output=True, timeout=15)
            if model_exists(name):
                print(f'  {name}: ({x:.2f}, {y:.2f}) z={z:.3f} OK (第{attempt}次发布)')
                return True
            time.sleep(1.0)
        print(f'  {name}: 生成失败（5 次发布后仍检测不到，检查 Gazebo 是否在运行）')
        return False
    finally:
        os.unlink(tmp)


MANIFEST = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        '.spawned_blocks.txt')


def clear_all() -> None:
    """删除记账文件中记录的所有块（gz model -d）"""
    if not os.path.exists(MANIFEST):
        print('没有记账文件，无块可删')
        return
    names = [n.strip() for n in open(MANIFEST) if n.strip()]
    deleted = 0
    for name in names:
        r = subprocess.run(['gz', 'model', '-m', name, '-d'],
                           env=gz_env(), capture_output=True, text=True,
                           timeout=15)
        if r.returncode == 0:
            deleted += 1
            print(f'  已删除 {name}')
        else:
            print(f'  跳过 {name}（可能已不存在）')
    os.unlink(MANIFEST)
    print(f'共删除 {deleted}/{len(names)}')


def main():
    ap = argparse.ArgumentParser(description='黄色区域随机生成红色地基块')
    ap.add_argument('-n', '--count', type=int, default=5, help='生成数量 (默认 5)')
    ap.add_argument('--size', type=float, default=0.30, help='块边长 m (默认 0.3)')
    ap.add_argument('--half', choices=['both', 'red', 'blue'], default='both',
                    help='落在哪个半场 (默认 both 红蓝两侧随机)')
    ap.add_argument('--prefix', default='red_block_', help='实体名前缀')
    ap.add_argument('--seed', type=int, default=None, help='随机种子(可复现)')
    ap.add_argument('--clear', action='store_true', help='删除之前生成的所有块')
    args = ap.parse_args()

    if args.clear:
        clear_all()
        return

    rng = random.Random(args.seed)
    print(f'生成 {args.count} 个 {args.size}m 红色地基块 '
          f'(黄色区域 x∈[{YELLOW_X0},{YELLOW_X1}], y∈[{YELLOW_Y0},{YELLOW_Y1}], 半场={args.half})')
    ok = 0
    for i in range(1, args.count + 1):
        if spawn_one(f'{args.prefix}{i}', args.size, args.half, rng):
            ok += 1
    # 记账：追加到 manifest，供 --clear 使用（同名会覆盖旧块）
    with open(MANIFEST, 'a') as f:
        for i in range(1, args.count + 1):
            f.write(f'{args.prefix}{i}\n')
    print(f'完成: {ok}/{args.count}')


if __name__ == '__main__':
    main()
