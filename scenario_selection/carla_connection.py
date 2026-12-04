# carla_connection.py
"""CARLA连接管理模块"""
import traceback
from config import Config

class CarlaConnectionManager:
    """CARLA连接管理器"""

    def __init__(self):
        self.client = None
        self.world = None
        self.carla_map = None
        self.current_map_name = None

        # 延迟导入 carla
        self._carla = None

    def _import_carla(self):
        """延迟导入 carla 模块"""
        if self._carla is None:
            import carla
            self._carla = carla
        return self._carla

    def connect(self, host=None, port=None, timeout=None):
        """
        连接到CARLA服务器

        Returns:
            tuple: (success: bool, message: str)
        """
        host = host or Config.CARLA_HOST
        port = port or Config.CARLA_PORT
        timeout = timeout or Config.CARLA_TIMEOUT

        try:
            try:
                carla = self._import_carla()
            except ImportError as error:
                raise RuntimeError(
                    "Install the CARLA 0.9.11 Python client or set CARLA_ROOT "
                    "to the installation containing PythonAPI."
                ) from error
            print(f"\n{'='*50}")
            print(f"[1/5] 创建 CARLA 客户端...")
            print(f"      地址: {host}:{port}")
            self.client = carla.Client(host, port)
            print(f"      ✓ 客户端对象创建成功")

            print(f"\n[2/5] 设置连接超时...")
            print(f"      超时时间: {timeout} 秒")
            self.client.set_timeout(timeout)
            print(f"      ✓ 超时设置完成")

            print(f"\n[3/5] 连接 CARLA 服务器...")
            self.world = self.client.get_world()
            print(f"      ✓ 成功获取世界对象")

            print(f"\n[4/5] 加载地图信息...")
            self.carla_map = self.world.get_map()
            self.current_map_name = self.carla_map.name.split('/')[-1]
            print(f"      地图名称: {self.current_map_name}")
            print(f"      ✓ 地图加载成功")

            print(f"\n{'='*50}")
            print(f"✓ CARLA 连接成功!")
            print(f"{'='*50}\n")

            return True, self.current_map_name

        except Exception as ex:
            print(f"\n{'='*50}")
            print(f"✗ CARLA 连接失败!")
            print(f"{'='*50}")
            print(f"异常类型: {type(ex).__name__}")
            print(f"异常信息: {ex}")
            print(f"\n详细堆栈:")
            traceback.print_exc()
            print(f"{'='*50}\n")

            error_msg = f"{type(ex).__name__}: {ex}"
            return False, error_msg

    def load_map(self, map_name):
        """
        加载指定地图

        Args:
            map_name: 地图名称

        Returns:
            tuple: (success: bool, message: str)
        """
        if not self.client:
            return False, "请先连接CARLA"

        try:
            print(f"\n{'='*50}")
            print(f"正在切换地图到: {map_name}")

            self.client.load_world(map_name)
            print(f"地图加载命令已发送，等待地图完全加载...")

            import time
            time.sleep(5)

            self.world = self.client.get_world()
            self.carla_map = self.world.get_map()
            self.current_map_name = self.carla_map.name.split('/')[-1]

            print(f"✓ 地图切换成功: {self.current_map_name}")
            print(f"{'='*50}\n")

            return True, self.current_map_name

        except Exception as ex:
            print(f"\n{'='*50}")
            print(f"✗ 地图加载失败!")
            print(f"异常类型: {type(ex).__name__}")
            print(f"异常信息: {ex}")
            traceback.print_exc()
            print(f"{'='*50}\n")

            return False, str(ex)

    def is_connected(self):
        """检查是否已连接"""
        return self.client is not None and self.carla_map is not None

    def get_map(self):
        """获取当前地图"""
        return self.carla_map

    def get_map_name(self):
        """获取当前地图名称"""
        return self.current_map_name
