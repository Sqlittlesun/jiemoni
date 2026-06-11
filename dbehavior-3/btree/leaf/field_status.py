from dbehavior.btree.leaf import ConditionLeaf

class CircleSeen(ConditionLeaf):
    def condition(self):
        return self.get_bb().circle_seen

class GoalSeen(ConditionLeaf):
    def condition(self):
        return self.get_bb().goal_seen

class LandmarkSeen(ConditionLeaf):
    """检查 YAML 配置的任意地标类型是否当前可见。

    从 ``bb.param.landmark_search_types`` 读取要搜索的地标类型列表，
    按列表顺序依次检查，任一可见即返回 True。
    """

    def condition(self):
        bb = self.get_bb()
        types = getattr(bb.param, 'landmark_search_types', None)
        if not types:
            return False
        if isinstance(types, str):
            types = [types]
        for lt in types:
            if lt == 'goal' and bb.goal_seen:
                return True
            if lt == 'circle' and bb.circle_seen:
                return True
        return False