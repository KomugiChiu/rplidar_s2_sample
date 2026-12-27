"""Discovery call counts and cache invalidation without requiring ROS or sockets."""
import asyncio
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from node_manager import Discovery, NodeManager


class GraphTests(unittest.TestCase):
    def test_large_graph_qos_cache(self):
        graph = Discovery()
        node = Mock()
        node.get_node_names_and_namespaces.return_value = [("bench", "/group")]
        node.get_service_names_and_types_by_node.return_value = []
        node.get_subscriber_names_and_types_by_node.return_value = []
        pubs = [(f"/t{i}", ["kind"]) for i in range(500)]
        node.get_publisher_names_and_types_by_node.return_value = pubs
        qos = SimpleNamespace(reliability=SimpleNamespace(name="RELIABLE"),
                              durability=SimpleNamespace(name="VOLATILE"))
        lookup = node.get_publishers_info_by_topic
        lookup.return_value = [SimpleNamespace(node_name="bench", node_namespace="/group",
                                               topic_type="kind", qos_profile=qos)]
        stub = SimpleNamespace(NodeNameNonExistentError=LookupError)
        with patch.dict(sys.modules, {"rclpy.node": stub}), patch("node_manager.time.monotonic") as now:
            now.return_value = 10.
            first = graph.scan(node)
            self.assertEqual(len(first[0]["publishers"]),500)
            now.return_value = 12.
            self.assertEqual(first, graph.scan(node))
            self.assertEqual(lookup.call_count,500)
            pubs[0] = ("/replacement", ["kind"])
            graph.scan(node)
            self.assertEqual(lookup.call_count,501)
            self.assertEqual(len(graph.cache),500)
            qos.reliability.name = "BEST_EFFORT"
            now.return_value = 43.
            self.assertEqual(graph.scan(node)[0]["publishers"][0]["reliability"], "BEST_EFFORT")
            self.assertEqual(lookup.call_count,1001)
            node.get_subscriptions_info_by_topic.assert_not_called()
            node.get_node_names_and_namespaces.return_value = []
            self.assertEqual(graph.scan(node),[])
            self.assertFalse(graph.cache)

    def test_shared_scan(self):
        async def run():
            manager = NodeManager(SimpleNamespace(node=Mock(),feeds={}),"ros")
            manager.discovery.scan = Mock(side_effect=[[],[],[{"name":"/camera"}]])
            frames = await asyncio.gather(*(manager.snapshot() for _ in range(10)))
            self.assertEqual(manager.discovery.scan.call_count,1)
            self.assertEqual({f["revision"] for f in frames},{1})
            manager.scanned -= 3
            self.assertEqual((await manager.snapshot())["revision"],1)
            manager.scanned -= 3
            self.assertEqual((await manager.snapshot())["revision"],2)
        # Simulate a scan that yields to all waiting clients without requiring
        # thread-to-event-loop socket wakeups in this unit test.
        async def scan_async(fn, node):
            await asyncio.sleep(0)
            return fn(node)
        with patch("node_manager.asyncio.to_thread", new=scan_async):
            asyncio.run(run())
