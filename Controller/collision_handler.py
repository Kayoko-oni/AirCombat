from typing import List, Tuple

from drones.base_drone import BaseDrone
from utils.geometry import distance

# 进攻方类型集合（供多处使用）
_OFFENSIVE_TYPES = {"AttackDrone", "TankDrone", "AntiRadiationDrone"}

def is_offensive_type(drone_type: str) -> bool:
    """判断是否为进攻方类型。"""
    return drone_type in _OFFENSIVE_TYPES


def detect_collisions(drones: List[BaseDrone], min_distance: float = 8.0) -> List[Tuple[BaseDrone, BaseDrone]]:
    """
    无人机碰撞检测
    参数:
        drones列表, 其元素为一个BaseeDrone类成员
        碰撞距离阈值: 8.0  
        返回一个列表(list), 其元素为一个包含两个无人机对象的元组(tuple)
        也就是说, 这个函数的输入是所有无人机的列表, 输出是发生了碰撞的无人机的组合的列表
    """
    if min_distance <= 0:
        return []
    # Sweep on X, rejecting distant candidates before the 3D distance test.
    # Return pairs in input order because damage resolution is order dependent.
    active = sorted((d.position[0], i, is_offensive_type(d.drone_type), d.position)
                    for i, d in enumerate(drones) if d.is_alive())
    pairs = []
    left = 0
    for right, (x, i, team, p) in enumerate(active):
        while x-active[left][0] >= min_distance:
            left += 1
        for _, j, other, q in active[left:right]:
            if team != other and abs(p[1]-q[1]) < min_distance and abs(p[2]-q[2]) < min_distance:
                if distance(p, q) < min_distance:
                    pairs.append((min(i, j), max(i, j)))
    return [(drones[i], drones[j]) for i, j in sorted(pairs)]



def resolve_collisions(collisions: List[Tuple[BaseDrone, BaseDrone]]) -> None:
    """处理发生碰撞的无人机对，计算相对速度, 计算碰撞后血量, 执行坠毁判断, 设置碰撞后速度方向"""
    for drone_a, drone_b in collisions:
        relative_speed = sum(abs(a - b) for a, b in zip(drone_a.velocity, drone_b.velocity))
        damage = max(35.0, min(130.0, relative_speed * 3.0))
        # 标记为碰撞造成的伤害，这样可视化在坠落阶段区分样式
        drone_a.death_cause = "collision"
        drone_b.death_cause = "collision"
        drone_a.apply_damage(damage)
        drone_b.apply_damage(damage)
        if drone_a.is_alive():
            drone_a.set_velocity([-v for v in drone_a.velocity])
        if drone_b.is_alive():
            drone_b.set_velocity([-v for v in drone_b.velocity])
    
    #每次取出collisions列表中的一个元组, 将它们的作为循环变量drone_a和drone_b参与循环
    #   计算两架无人机的相对速度: 近似为 vxa+vya+vza-vxb-vyb-vzb, 做的是标量的计算, 可能需要讨论过后更改
    #    damege为碰撞造成的伤害, 现在的版本是, 伤害限定在35~130之间, 等于相对速度*3, 这个方法肯定是有问题的, 需要讨论后修改
    #   调用drones —— base_drone —— apply_damge函数, 让两架无人机受到数值为damege的伤害
    #   若碰撞后无人机仍然存活, 则设置其速度为碰撞前速度的反向
    
