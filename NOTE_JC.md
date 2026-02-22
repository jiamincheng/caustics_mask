# Quick Start: ORB SLAM3 Mono + EuRoC Sample + Caustics Mask

1 重新编译

```bash
cd ~/ros2_ws
colcon build --packages-select ros2_orb_slam3

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

2 终端 A 跑 ORB

```bash
ros2 run ros2_orb_slam3 mono_node_cpp
```

3 终端 B 跑 driver 并发布 half mask

```bash
cd ~/ros2_ws/src/ros2_orb_slam3/scripts
python3 mono_driver_node.py --ros-args -p settings_name:=EuRoC -p image_seq:=sample_euroc_MH05 -p publish_simple_mask:=True
```





陛下，您现在贴的 `common.cpp` 是订阅和使用 mask 的地方，它不应该负责“生成真正的 caustics mask”。真正的 caustics mask 逻辑应该放在 `caustics_mask` 这个包里，也就是发布 `/caustics/mask` 的那个节点里。

您想要的逻辑是。

1 从输入图像计算亮度
2 找到亮度最强的 5% 像素
3 把这些像素标记为 caustics
4 发布 `sensor_msgs/msg/Image` 的 `mono8` mask
5 mask 的 header 必须跟输入图像一致

下面我直接给您一个可以用的完整节点文件，实现 “最亮 5% 作为 caustics” 的 mask。您把它放进 `caustics_mask` 包里就能跑。

## 1 新建或覆盖这个文件

路径建议是

```
~/ros2_ws/src/caustics_mask/caustics_mask/caustics_mask_node.py
```

把下面完整内容复制进去。

```python
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import numpy as np
import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image


class CausticsMaskNode(Node):
    def __init__(self):
        super().__init__("caustics_mask_node")

        self.declare_parameter("image_topic", "/mono_py_driver/img_msg")
        self.declare_parameter("mask_topic", "/caustics/mask")
        self.declare_parameter("top_percent", 5.0)
        self.declare_parameter("min_threshold", 0)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.mask_topic = str(self.get_parameter("mask_topic").value)
        self.top_percent = float(self.get_parameter("top_percent").value)
        self.min_threshold = int(self.get_parameter("min_threshold").value)

        if self.top_percent <= 0.0:
            self.top_percent = 0.1
        if self.top_percent >= 100.0:
            self.top_percent = 99.9

        self.br = CvBridge()

        self.mask_pub = self.create_publisher(Image, self.mask_topic, qos_profile_sensor_data)
        self.img_sub = self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)

        self.get_logger().info(f"Subscribed image_topic: {self.image_topic}")
        self.get_logger().info(f"Publishing mask_topic: {self.mask_topic}")
        self.get_logger().info(f"Caustics definition: brightest top {self.top_percent}% pixels")

    def on_image(self, msg: Image):
        try:
            cv_img = self.br.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as e:
            self.get_logger().warn(f"cv_bridge convert failed: {e}")
            return

        if cv_img is None or cv_img.size == 0:
            return

        if len(cv_img.shape) == 3:
            if cv_img.shape[2] == 3:
                gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
            elif cv_img.shape[2] == 4:
                gray = cv2.cvtColor(cv_img, cv2.COLOR_BGRA2GRAY)
            else:
                gray = cv_img[:, :, 0].astype(np.uint8)
        else:
            gray = cv_img.astype(np.uint8)

        flat = gray.reshape(-1)

        p = 100.0 - self.top_percent
        thr = float(np.percentile(flat, p))

        if thr < self.min_threshold:
            thr = float(self.min_threshold)

        caustics = gray >= thr

        mask = np.zeros_like(gray, dtype=np.uint8)
        mask[~caustics] = 255

        out = self.br.cv2_to_imgmsg(mask, encoding="mono8")
        out.header = msg.header
        self.mask_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CausticsMaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
```

这个 mask 的含义是。

caustics 区域是最亮 5% 像素
这些像素在 mask 里是 0
非 caustics 区域在 mask 里是 255
这跟您 `common.cpp` 里 `bitwise_and` 的约定完全一致

## 2 先用最稳的方式直接运行它

先不要纠结 ros2 run，直接 python3 跑，最不容易踩坑。

Terminal C 运行 caustics mask

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/caustics_mask/caustics_mask/caustics_mask_node.py --ros-args -p image_topic:=/mono_py_driver/img_msg -p top_percent:=5.0
```

这时您再检查

```bash
ros2 topic info /caustics/mask -v
ros2 topic hz /caustics/mask
```

您应该看到 Publisher 是 caustics_mask_node，Subscriber 是 mono_node_cpp

## 3 再运行 ORB SLAM3

Terminal A 运行 mono_node_cpp
Terminal B 运行 mono_driver_node.py 只发布图像就行，不需要再发 half mask

如果您之前 driver 也在发 `/caustics/mask`，请把 driver 的 `publish_simple_mask` 关掉，否则同一个 topic 会有两个发布者，结果会混在一起。

driver 建议这样跑

```bash
cd ~/ros2_ws/src/ros2_orb_slam3/scripts
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 mono_driver_node.py --ros-args -p settings_name:=EuRoC -p image_seq:=sample_euroc_MH05 -p publish_simple_mask:=False
```

## 4 您改 caustics_mask 逻辑后会不会影响 ORB 结果

会的。

因为 ORB 节点订阅的是 `/caustics/mask`
只要您重新启动 caustics_mask_node，它发布的 mask 变了，ORB 过滤图像就会变，特征点分布也会变

需要满足两点。

1 修改后重启 caustics_mask_node
2 运行时只有一个发布者在发布 `/caustics/mask`

## 5 如果您一定要 ros2 run 方式

那就需要把这个脚本注册成 entry point。您把 `~/ros2_ws/src/caustics_mask/setup.py` 和 `package.xml` 贴出来，我会给您完整改好版本，让您能直接

```
ros2 run caustics_mask caustics_mask_node
```

现在先用 python3 方式，您立刻就能看到效果。

如果您运行后发现 mask 太激进或太少，您就把 `top_percent` 改成 2.0 或 10.0 试一下。

明白，陛下。那我们完全不动 `common.cpp`，另外开一个独立的 ROS2 节点，只负责订阅 `/caustics/mask` 并开窗口显示出来。

下面给您一个完整可运行的 Python 节点文件。它会同时显示两个窗口。

1 `caustics_mask` 直接显示黑白 mask
2 `caustics_overlay` 把 mask 叠加到图像上，caustics 区域用黄色显示

前提是您同时有图像话题 `/mono_py_driver/img_msg`。

## 1 新建文件

建议放这里
`~/ros2_ws/src/caustics_mask/caustics_mask/mask_viewer.py`

把下面完整内容复制进去。

```python
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import numpy as np
import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image


class MaskViewer(Node):
    def __init__(self):
        super().__init__("caustics_mask_viewer")

        self.declare_parameter("mask_topic", "/caustics/mask")
        self.declare_parameter("image_topic", "/mono_py_driver/img_msg")
        self.declare_parameter("show_overlay", True)

        self.mask_topic = str(self.get_parameter("mask_topic").value)
        self.image_topic = str(self.get_parameter("image_topic").value)
        self.show_overlay = bool(self.get_parameter("show_overlay").value)

        self.br = CvBridge()
        self.last_img = None
        self.last_mask = None

        self.sub_mask = self.create_subscription(
            Image, self.mask_topic, self.on_mask, qos_profile_sensor_data
        )
        self.sub_img = self.create_subscription(
            Image, self.image_topic, self.on_img, qos_profile_sensor_data
        )

        self.timer = self.create_timer(0.03, self.on_timer)

        self.get_logger().info(f"Subscribing mask: {self.mask_topic}")
        self.get_logger().info(f"Subscribing image: {self.image_topic}")
        self.get_logger().info(f"Overlay enabled: {self.show_overlay}")

    def on_img(self, msg: Image):
        try:
            img = self.br.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception:
            return

        if img is None or img.size == 0:
            return

        if len(img.shape) == 3:
            if img.shape[2] == 3:
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            elif img.shape[2] == 4:
                gray = cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)
            else:
                gray = img[:, :, 0]
        else:
            gray = img

        self.last_img = gray.astype(np.uint8)

    def on_mask(self, msg: Image):
        try:
            mask = self.br.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except Exception:
            return

        if mask is None or mask.size == 0:
            return

        self.last_mask = mask.astype(np.uint8)

    def on_timer(self):
        if self.last_mask is None:
            return

        cv2.imshow("caustics_mask", self.last_mask)
        cv2.waitKey(1)

        if not self.show_overlay:
            return

        if self.last_img is None:
            return

        img = self.last_img
        mask = self.last_mask

        if mask.shape != img.shape:
            mask = cv2.resize(mask, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)

        vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

        caustics_region = (mask == 0)
        vis[caustics_region] = (0, 255, 255)

        cv2.imshow("caustics_overlay", vis)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = MaskViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
```

## 2 运行它

直接 python3 跑就行，不需要 build。

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/caustics_mask/caustics_mask/mask_viewer.py
```

如果您图像话题不是 `/mono_py_driver/img_msg`，可以改参数。

```bash
python3 ~/ros2_ws/src/caustics_mask/caustics_mask/mask_viewer.py --ros-args -p image_topic:=/mono_py_driver/img_msg -p mask_topic:=/caustics/mask
```

## 3 您会看到什么

1 黑白窗口 `caustics_mask`
黑色通常代表 caustics 区域
白色代表非 caustics

2 黄色叠加窗口 `caustics_overlay`
黄色就是 caustics 区域，方便直观看是否合理

如果您想把黄色改成红色或半透明也行，我可以继续给您改这个 viewer，不动任何 SLAM 代码。



陛下，我用最简单的话把事情说清楚。

## 1 我修改了什么文件

我让您修改这个文件

```
~/ros2_ws/src/caustics_mask/caustics_mask/caustics_mask_node.py
```

我没有让您改 `common.cpp`。

## 2 修改后的逻辑是什么

以前您的 mask 是假的，例如上半部分一刀切或简单 5% 最亮。

现在我让 `caustics_mask_node.py` 用您给的那份脚本里的真实检测逻辑。

真实逻辑是把两种区域都当成 caustics

1 亮度很高的区域
灰度图里亮度超过某个百分位阈值，默认取最亮的 5%
也就是 `bright_pct = 95`

2 高频闪烁区域
先把亮度做一个很大的高斯模糊得到低频
再用 原亮度减去低频 得到高频部分
高频能量很大并且亮度也不低的区域也算 caustics
默认参数是
blur_sigma = 25
energy_pct = 85
hf_bright_pct = 40

最后把这两类合并
再做形态学 close 和 dilate
再删掉太小的小块

输出 mask 的含义保持不变

mask 像素 255 表示干净区域，允许 ORB 用
mask 像素 0 表示 caustics 区域，ORB 会过滤掉

## 3 做了什么变动

简单说就是

以前 caustics_mask_node 可能只会做一半一半或简单阈值
现在它会实时从输入图像计算 caustics mask，然后发布到 `/caustics/mask`

ORB 节点不变，它只负责订阅 `/caustics/mask` 并过滤图像。

## 4 修改后怎么运行

您仍然是 3 个终端。

### Terminal A 运行 ORB SLAM3 节点

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ros2_orb_slam3 mono_node_cpp
```

### Terminal B 运行数据 driver 发布图像

这个 driver 只负责发图像，不要再让它发半屏 mask。

如果您 driver 里有 `publish_simple_mask` 这种参数，请关掉。

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ros2_orb_slam3 mono_driver_node.py --ros-args -p settings_name:=EuRoC -p image_seq:=sample_euroc_MH05
```

如果您之前改过 driver 让它发 mask，请把它改回去，或者把发 mask 的功能关闭。

### Terminal C 运行真正的 caustics mask 节点

我建议先用 python3 直接跑，最稳，不用管 setup.py。

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/caustics_mask/caustics_mask/caustics_mask_node.py --ros-args \
  -p image_topic:=/mono_py_driver/img_msg \
  -p mask_topic:=/caustics/mask \
  -p bright_pct:=95.0 \
  -p blur_sigma:=25.0 \
  -p energy_pct:=85.0 \
  -p hf_bright_pct:=40.0
```

## 5 需要重新 build 吗

如果您只是改了这个 Python 文件，通常不需要 build，因为我们用 python3 直接运行它。

但如果您想以后用 `ros2 run caustics_mask caustics_mask_node` 方式运行，那就需要改 setup.py 并重新 build。您现在先不要走那条路，先跑通。

## 6 如何确认它真的生效

运行起来后，执行这个命令

```bash
ros2 topic info /caustics/mask -v
```

您必须看到两件事

Publisher 是 caustics_mask_node
Subscriber 是 /mono_node_cpp

看到这两行就说明 ORB 已经在用您新的真实 mask。

如果您愿意，我也可以给您一个单独的 viewer 节点，不改任何代码，直接开窗口显示 mask 是什么。





陛下，我用最简单的方式把每个终端需要跑的命令写清楚。您照着一行一行复制就行。

下面默认您在本机 Ubuntu 桌面里操作，如果您是 SSH 没有桌面，会看不到窗口，我最后也给您检查命令。

## Terminal A 运行 ORB SLAM3

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ros2_orb_slam3 mono_node_cpp
```

## Terminal B 运行数据 driver 发布图像

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ros2_orb_slam3 mono_driver_node.py --ros-args -p settings_name:=EuRoC -p image_seq:=sample_euroc_MH05
```

## Terminal C 运行 caustics mask 节点发布 /caustics/mask

用 python3 直接跑最稳

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/caustics_mask/caustics_mask/caustics_mask_node.py --ros-args -p image_topic:=/mono_py_driver/img_msg -p mask_topic:=/caustics/mask
```

## Terminal D 运行 viewer 开窗口看 mask

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/caustics_mask/caustics_mask/mask_viewer.py
```

您应该看到两个窗口

1 caustics_mask 白色是保留 黑色是 caustics
2 caustics_overlay 黄色是 caustics

------

# 您现在看不到窗口，最常见原因和立刻检查

在 Terminal D 里先运行

```bash
echo $DISPLAY
```

如果输出是空的，说明您当前没有 GUI 显示环境，所以 OpenCV 窗口弹不出来。

再运行一个最简单的 GUI 测试

```bash
python3 - <<'PY'
import cv2, numpy as np
img = np.zeros((200,300,3), np.uint8)
cv2.putText(img,"TEST",(30,120),cv2.FONT_HERSHEY_SIMPLEX,2,(255,255,255),3)
cv2.imshow("test", img)
cv2.waitKey(0)
PY
```

如果这个都看不到，那就不是 mask 的问题，是没有图形界面或 DISPLAY 问题。

------

# 另外确认 mask 有没有真的在跑

任意一个终端执行

```bash
ros2 topic hz /caustics/mask
ros2 topic info /caustics/mask -v
```

您要看到

1 hz 有数值 例如 20Hz
2 Subscriber 里有 mono_node_cpp 和 mask_viewer

把这两条命令的输出贴我，我就能马上判断您是 GUI 问题还是 topic 没连上。
