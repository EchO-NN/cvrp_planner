"""Write one legacy-compatible waypoint XML file per vehicle."""

import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node

from .config import output_dir


def main(args=None):
    rclpy.init(args=args)
    node = Node('xml_splitter_node')
    try:
        directory = output_dir({'output_dir': node.declare_parameter('output_dir', '').value})
        root = ET.parse(directory / 'cvrp_solution.xml').getroot()
        for vehicle in root.findall('Vehicle'):
            vehicle_id = vehicle.get('id', '')
            if not vehicle_id.isdecimal():
                raise ValueError('车辆 id 必须是非负整数')
            split = ET.Element(root.tag)
            split.append(vehicle)
            path = directory / f'cvrp_solution_vehicle_{vehicle_id}.xml'
            ET.ElementTree(split).write(path, encoding='utf-8', xml_declaration=True)
            node.get_logger().info(f'已输出 {path}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
