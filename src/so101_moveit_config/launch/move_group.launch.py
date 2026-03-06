from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch

def generate_launch_description():
    # 这里只修正了 package_name 的拼写！
    moveit_config = MoveItConfigsBuilder("so101_urdf", package_name="so101_moveit_config").to_moveit_configs()
    return generate_move_group_launch(moveit_config)
