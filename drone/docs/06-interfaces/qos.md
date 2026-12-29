# QoS 及資料有效性

唯讀訂閱使用 qos_profile_sensor_data。以 ros2 topic info -v /odom 核對兩端可靠度、耐久性和深度，再比對到達率。倉儲靜態標記另需 Transient Local。接收時間只描述主機目前看到的資料年齡。

[訂閱端](../../web_mission_dashboard/topics.py)
