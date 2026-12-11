"""Small serializable validation diagnostics, never a collision certificate."""


def validation_detail(failure):
    result = {}
    keys = {'reason', 'check', 'point_index', 'edge_index', 'robot_geom', 'body_id',
            'segment_id', 'geometry_model', 'revision_before', 'revision_after'}
    def visit(item, depth=0):
        if not isinstance(item, dict) or depth > 5:
            return
        for key, value in item.items():
            if key in keys and isinstance(value, (str, int, float, bool, type(None))):
                result[key] = value
            elif isinstance(value, dict):
                visit(value, depth + 1)
    visit(failure)
    return result
