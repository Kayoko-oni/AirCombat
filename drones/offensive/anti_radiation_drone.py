"""雷达攻击机（沿用 AntiRadiationDrone 的类名与机型字符串）。

设计变更（2026-10-31）：
- 不再干扰/屏蔽防守方感知，也不再自毁；
- 行为与普通攻击机一致（飞到目标后撞击并造成伤害），但**目标是地面雷达设施**；
- 雷达全部损毁后，目标自动切换为基地，退化为普通攻击机。

保留 `drone_type="AntiRadiationDrone"`，是为了让评估器既有的击杀统计
（`attacker_types` 集合）不需要改动。
"""

from __future__ import annotations

from typing import List, Optional

from drones.base_drone import BaseDrone


class AntiRadiationDrone(BaseDrone):
    """雷达攻击机。

    属性：
        radar_target: 当前锁定的雷达设施（`RadarFacility`），None 表示无雷达可打，
            此时按普通攻击机处理，目标是基地。
        attack_radius: 撞击判定半径（米）。
    """

    def __init__(self, name: str, position=None, config=None):
        config = config or {}
        super().__init__(
            name=name,
            drone_type="AntiRadiationDrone",
            position=position or [0.0, 0.0, 0.0],
            velocity=[config.get("speed", 10.0), 0.0, 0.0],
            health=config.get("health", 45.0),
            attack_power=config.get("attack_power", 25.0),
            battery=config.get("battery", 270.0),
            max_speed=config.get("max_speed", 28.0),
        )

        # 目标雷达（由 main 在生成时分配）
        self.radar_target = None
        # 撞击判定半径：与基地碰撞半径同量级
        self.attack_radius: float = float(config.get("attack_radius", 15.0))

    # ------------------------------------------------------------------
    # 目标管理
    # ------------------------------------------------------------------
    def assign_radar(self, radar) -> None:
        """锁定一座雷达；传 None 表示无雷达可打（退化为普通攻击机）。"""
        self.radar_target = radar

    @property
    def target_position(self) -> Optional[List[float]]:
        """当前攻击目标的坐标；None 表示由调用方决定（基地）。"""
        radar = self.radar_target
        if radar is not None and getattr(radar, "is_alive", lambda: False)():
            return list(radar.position)
        return None

    # ------------------------------------------------------------------
    # 撞击雷达
    # ------------------------------------------------------------------
    def try_hit_radar(self) -> bool:
        """若已贴近目标雷达则撞击：扣雷达血、自身坠毁，返回 True。

        由 `main.update_chase_strategy` 每帧调用。
        """
        if not self.is_alive():
            return False
        radar = self.radar_target
        if radar is None or not getattr(radar, "is_alive", lambda: False)():
            return False

        dx = self.position[0] - radar.position[0]
        dy = self.position[1] - radar.position[1]
        if dx * dx + dy * dy > self.attack_radius ** 2:
            return False

        radar.take_damage(self.attack_power)
        self.death_cause = "collision"
        self.apply_damage(self.health)
        return True
