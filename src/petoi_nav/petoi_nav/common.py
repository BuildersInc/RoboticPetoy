import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSDurabilityPolicy, QoSProfile

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def declare_field_parameters(node):
    width = node.declare_parameter('field.width_m', 0.380).value
    height = node.declare_parameter('field.height_m', 0.287).value
    rows = node.declare_parameter('grid.rows', 3).value
    cols = node.declare_parameter('grid.cols', 4).value
    cell_size = declare_grid_parameters(node)[1]
    if cell_size > 0:
        from petoi_nav.field import cells_for_size
        rows, cols = cells_for_size(height, cell_size), cells_for_size(width, cell_size)
    return width, height, rows, cols


def declare_grid_parameters(node):
    """(targets, cell_size_m); declared once per node, safe to call repeatedly."""
    def get(name, default):
        if not node.has_parameter(name):
            node.declare_parameter(name, default)
        return node.get_parameter(name).value
    return get('grid.targets', 'corners'), float(get('grid.cell_size_m', 0.0))


def declare_lattice(node):
    from petoi_nav.field import Lattice
    targets, cell_size = declare_grid_parameters(node)
    return Lattice(*declare_field_parameters(node), targets, cell_size)


def run(node_class, multithreaded=False):
    rclpy.init()
    node = node_class()
    executor = MultiThreadedExecutor() if multithreaded else rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if hasattr(node, 'shutdown'):
            node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
