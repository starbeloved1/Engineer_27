"""Ask live nodes for their declared values without blocking ROS callbacks."""
import time
from rcl_interfaces.msg import ParameterEvent
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_profile_parameter_events

NODES = {'/engineer_mtc', '/icp_registration', '/yolo_detector', '/hardware_supervisor',
         '/pose_detector', '/pnp_solver', '/vision_supervisor', '/model_cloud_publisher'}


def relevant(name):
    # Skip large robot model XML, meshes and MoveIt plugin descriptions.
    return not name.startswith(('robot_description', 'qos_overrides.', 'ompl.'))


class Parameters:
    def __init__(self, node, send):
        self.node, self.send = node, send
        self.clients, self.pending, self.done = {}, {}, set()
        node.create_subscription(ParameterEvent, '/parameter_events', self.changed,
                                 qos_profile_parameter_events)
        node.create_timer(1., self.check)

    def changed(self, msg):
        if msg.node not in NODES:
            return
        self.done.discard(msg.node)
        if msg.changed_parameters or msg.deleted_parameters:
            self.send('parameters_changed', msg)

    def check(self):
        live = {('/' + ns.strip('/') + '/' + name).replace('//', '/')
                for name, ns in self.node.get_node_names_and_namespaces()} & NODES
        self.done.intersection_update(live)
        for name in live - self.done:
            if name not in self.clients:
                self.clients[name] = (self.node.create_client(ListParameters, name+'/list_parameters'),
                                      self.node.create_client(GetParameters, name+'/get_parameters'))
            listing, getter = self.clients[name]
            if name not in self.pending:
                if listing.service_is_ready() and getter.service_is_ready():
                    self.pending[name] = (time.monotonic(), listing.call_async(ListParameters.Request()), None)
                continue
            start, future, names = self.pending[name]
            if not future.done():
                if time.monotonic() - start > 5:
                    future.cancel()
                    del self.pending[name]
                continue
            del self.pending[name]
            if future.exception():
                continue
            if names is None:
                names = [k for k in future.result().result.names if relevant(k)]
                self.pending[name] = (time.monotonic(), getter.call_async(GetParameters.Request(names=names)), names)
            else:
                values = {k: parameter_value_to_python(v) for k, v in zip(names, future.result().values)}
                self.send('parameters', {name: values})
                self.done.add(name)
